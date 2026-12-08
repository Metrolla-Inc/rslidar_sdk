#!/usr/bin/env python3
"""Subscribe to the driver's point cloud while it plays a recording (inside the image, as the
driver's uid, in the driver's network namespace) and check what comes out.

Usage: check_recording.py --topic T --frame F --clouds N --rate HZ --stamps now|recorded
                          [--rpm 600|1200] [--start-packet K] [--tail-packets K]
                          [--t0 SECONDS --span SECONDS] [--timeout S]
Prints a JSON report; exit 0 when every check passed, 1 otherwise.

The recording is robosense_pcap.py's synthetic RS-Helios capture. Checks:
* sensor_msgs/PointCloud2 on T with frame F; fields x, y, z, intensity float32 at 0, 4, 8, 12
  (point_step 16), as live;
* every cloud is a whole rotation (at 600 rpm: every point within 1e-4 m of the reference decoder,
  as the live check), or one of the part-rotations a file gives: the file's start (from
  --start-packet to the end of a rotation: the first cloud, and after each loop) and its end
  (--tail-packets packets from azimuth 0: before each loop), each the matching slice of a whole one;
* the rate: clouds a second by arrival within 20% of --rate (the sensor's own, not the file read
  as fast as it goes), and N clouds are more than the file holds, so the loop works;
* stamps "now": the host clock (within a second of arrival), never going backwards;
  "recorded": the packets' own time, inside the capture (--t0, --span), going back at each loop.
  The first cloud is not judged: rs_driver stamps the part-rotation it starts with 0, live as well.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import struct
import sys
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2

sys.path.insert(0, str(Path(__file__).resolve().parent))
import robosense_packets as rp  # noqa: E402

PACKET_POINTS = rp.HELIOS_BLOCKS * rp.HELIOS_LASERS  # 384 points a packet


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--topic", required=True)
    ap.add_argument("--frame", required=True)
    ap.add_argument("--clouds", type=int, required=True)
    ap.add_argument("--rate", type=float, required=True)
    ap.add_argument("--stamps", required=True, choices=("now", "recorded"))
    ap.add_argument("--rpm", type=int, default=600, choices=(600, 1200))
    ap.add_argument("--start-packet", type=int, default=0)
    ap.add_argument("--tail-packets", type=int, default=0)
    ap.add_argument("--t0", type=float, default=0.0)
    ap.add_argument("--span", type=float, default=0.0)
    ap.add_argument("--timeout", type=float, default=120.0)
    args = ap.parse_args()

    per_round = rp.HELIOS_PACKETS_PER_ROUND * 600 // args.rpm
    whole_n = per_round * PACKET_POINTS
    head_n = (per_round - args.start_packet) * PACKET_POINTS if args.start_packet else None
    tail_n = args.tail_packets * PACKET_POINTS if args.tail_packets else None
    got: list[tuple[float, PointCloud2]] = []

    rclpy.init()
    node = Node("rslidar_recording_check")
    qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
    node.create_subscription(PointCloud2, args.topic, lambda m: got.append((time.time(), m)), qos)
    deadline = time.time() + args.timeout
    while time.time() < deadline and len(got) < args.clouds:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.shutdown()

    problems: list[str] = []
    report: dict = {"topic": args.topic, "received": len(got), "wanted": args.clouds}
    if len(got) < args.clouds:
        problems.append(f"received {len(got)} of {args.clouds} clouds on {args.topic} in {args.timeout:.0f} s")
    if len(got) < 3:
        report["problems"] = problems
        print(json.dumps(report, indent=1))
        return 1

    # --- layout and points
    whole_data = None
    kinds = {"whole": 0, "file start": 0, "file end": 0, "other": 0}
    sizes: dict[int, int] = {}
    pending: list[tuple[int, str, bytes]] = []  # part-rotations seen before the first whole one
    for index, (_, msg) in enumerate(got):
        n = msg.width * msg.height
        sizes[n] = sizes.get(n, 0) + 1
        fields = [(f.name, f.offset, f.datatype, f.count) for f in msg.fields]
        report.setdefault("frame_id", msg.header.frame_id)
        report.setdefault("layout", {"width": msg.width, "height": msg.height, "point_step": msg.point_step,
                                     "fields": fields, "is_dense": msg.is_dense})
        if msg.header.frame_id != args.frame:
            problems.append(f"cloud {index}: frame_id {msg.header.frame_id!r}, expected {args.frame!r}")
            break
        if fields[:4] != [("x", 0, 7, 1), ("y", 4, 7, 1), ("z", 8, 7, 1), ("intensity", 12, 7, 1)] \
                or msg.point_step != 16:
            problems.append(f"cloud {index}: fields {fields} point_step {msg.point_step}")
            break
        data = bytes(msg.data)
        if n == whole_n:
            kinds["whole"] += 1
            # As live: one row per block, one column per laser (the vendor's send_by_rows false).
            if (msg.height, msg.width) != (whole_n // rp.HELIOS_LASERS, rp.HELIOS_LASERS):
                problems.append(f"cloud {index}: {msg.height} x {msg.width}, expected an organised "
                                f"{whole_n // rp.HELIOS_LASERS} x {rp.HELIOS_LASERS} cloud as live")
            if whole_data is None:
                whole_data = data
            elif data != whole_data:
                problems.append(f"cloud {index}: a whole rotation that differs from the first whole one")
        elif n == head_n:
            kinds["file start"] += 1
            pending.append((index, "end", data))
        elif n == tail_n:
            kinds["file end"] += 1
            pending.append((index, "start", data))
        else:
            kinds["other"] += 1
            problems.append(f"cloud {index}: {n} points: not a whole rotation ({whole_n}), the file's "
                            f"start ({head_n}) or its end ({tail_n})")
    report["clouds"] = kinds
    report["cloud_sizes"] = {str(k): v for k, v in sorted(sizes.items())}
    if whole_data is None:
        problems.append("no whole rotation among the clouds")
    else:
        for index, where, data in pending:  # a part-rotation is the matching slice of a whole one
            same = whole_data[-len(data):] == data if where == "end" else whole_data[:len(data)] == data
            if not same:
                problems.append(f"cloud {index}: a part-rotation that is not the {where} of a whole one")
        report["data_sha256"] = hashlib.sha256(whole_data).hexdigest()
        if args.rpm == 600:  # the reference decoder is the 600 rpm one (as the live check)
            max_err, bad = 0.0, 0
            for i, (rx, ry, rz, ri) in enumerate(rp.reference("RSHELIOS")):
                x, y, z, inten = struct.unpack_from("<4f", whole_data, i * 16)
                if math.isnan(rx):
                    ok = math.isnan(x) and math.isnan(y) and math.isnan(z) and inten == 0
                else:
                    err = max(abs(x - rx), abs(y - ry), abs(z - rz))
                    max_err = max(max_err, err)
                    ok = err <= 1e-4 and inten == ri
                if not ok:
                    if bad == 0:
                        problems.append(f"point {i}: ({x}, {y}, {z}, {inten}), expected ({rx}, {ry}, {rz}, {ri})")
                    bad += 1
            if bad:
                problems.append(f"{bad} of {whole_n} points differ from the reference")
            report["max_error_m"] = max_err

    # --- rate (by arrival; the first cloud may have waited for discovery)
    arrivals = [a for a, _ in got[1:]]
    rate = (len(arrivals) - 1) / (arrivals[-1] - arrivals[0]) if arrivals[-1] > arrivals[0] else 0.0
    report["rate_hz"] = round(rate, 2)
    if not args.rate * 0.8 <= rate <= args.rate * 1.2:
        problems.append(f"{rate:.2f} clouds a second by arrival, expected {args.rate:g} within 20%")

    # --- stamps (not the first cloud)
    stamps = [m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for _, m in got]
    steps = [b - a for a, b in zip(stamps[1:], stamps[2:])]
    report["first_stamp"] = stamps[0]
    report["stamp_steps_s"] = {"min": round(min(steps), 4), "max": round(max(steps), 4),
                               "mean": round(sum(steps) / len(steps), 4)}
    back = sum(1 for step in steps if step <= 0)
    report["stamps_going_back"] = back
    if args.stamps == "now":
        if back:
            problems.append(f"{back} stamps did not advance (RECORDING_STAMPS=now must never go backwards)")
        lags = [a - s for (a, _), s in zip(got[1:], stamps[1:])]
        report["stamp_lag_s"] = {"min": round(min(lags), 3), "max": round(max(lags), 3)}
        if not all(-0.05 <= lag <= 1.0 for lag in lags):
            problems.append(f"stamps are not the host clock at arrival: lag {min(lags):.3f} .. {max(lags):.3f} s")
        if stamps[0] > stamps[1]:
            problems.append("the first cloud is stamped after the second")
        mean = (stamps[-1] - stamps[1]) / (len(stamps) - 2)
        if not 0.8 / args.rate <= mean <= 1.2 / args.rate:
            problems.append(f"stamps {mean:.4f} s apart on average, expected {1 / args.rate:.4f} within 20%")
    else:
        outside = [s for s in stamps[1:] if not args.t0 - 0.01 <= s <= args.t0 + args.span + 0.01]
        if outside:
            problems.append(f"{len(outside)} stamps outside the capture's own time "
                            f"({args.t0} .. {args.t0 + args.span}), first {outside[0]}")
        period = 1.0 / args.rate
        forward = [step for step in steps if step > 0]
        odd = [round(step, 4) for step in forward if not 0.25 * period <= step <= 1.2 * period]
        if odd:
            problems.append(f"recorded stamps not at the capture's own spacing: {odd[:5]}")
        if kinds["whole"] + kinds["file start"] + kinds["file end"] > args.span * args.rate + 3 and back == 0:
            problems.append("more clouds than the file holds but the recorded time never went back (no loop?)")
    report["problems"] = problems
    print(json.dumps(report, indent=1))
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
