#!/usr/bin/env python3
"""Synthetic RoboSense captures for the recording-playback tests (standard library only).

The packets are robosense_packets.py's (the fake sensor's): RS-Helios at 600 rpm (10 Hz; or 1200
rpm, 20 Hz) and RS-LiDAR-M1, wrapped in Ethernet/IPv4/UDP frames and written as classic pcap or
pcapng. No real sensor's packets are in here or anywhere in the repository.

A capture is a list of (time, frame) records; the record time and the packet's own (sensor) time
are the same clock, starting at T0.

Usage:
  robosense_pcap.py OUT --model RSHELIOS|RSM1 [--frames N] [--start-packet K] [--rpm 600|1200]
                    [--format pcap|pcapng] [--data-port 6699] [--device-port 7788] [--no-difop]
  robosense_pcap.py --fixtures DIR     the small files of the regression goldens (the smoke test
                                       mounts the same files at /var/lib/metrolla/recordings)
"""

from __future__ import annotations

import argparse
import os
import struct
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import robosense_packets as rp  # noqa: E402

T0 = 1_700_000_000.0  # the captures' first record time, and the fake sensor's clock at that record
SENSOR = "192.168.1.200"  # the RoboSense factory address
HOST = "192.168.1.102"
SENSOR_MAC = bytes.fromhex("020000000001")
HOST_MAC = bytes.fromhex("020000000002")
TS_AT = {"RSHELIOS": 20, "RSM1": 10}  # where the MSOP packet's own time is

LINKTYPE_ETHERNET = 1
LINKTYPE_LINUX_SLL = 113


def _ip4(text: str) -> bytes:
    return bytes(int(part) for part in text.split("."))


def _checksum(data: bytes) -> int:
    if len(data) % 2:
        data += b"\x00"
    total = sum(struct.unpack(f"!{len(data) // 2}H", data))
    while total >> 16:
        total = (total & 0xFFFF) + (total >> 16)
    return ~total & 0xFFFF


def udp_frame(payload: bytes, dst_port: int, *, src: str = SENSOR, dst: str = HOST, src_port: int = 6699,
              vlan: int | None = None, ipv6: bool = False, ip_options: bytes = b"",
              more_fragments: bool = False) -> bytes:
    """An Ethernet frame carrying one UDP datagram: IPv4 (optionally with options, the
    more-fragments flag, an 802.1Q tag) or IPv6."""
    udp = struct.pack("!HHHH", src_port, dst_port, 8 + len(payload), 0) + payload
    if ipv6:
        ether_type = 0x86DD
        address = lambda text: b"\xfd\x00" + bytes(10) + _ip4(text)  # noqa: E731
        ip = struct.pack("!IHBB", 0x60000000, len(udp), 17, 64) + address(src) + address(dst)
    else:
        ether_type = 0x0800
        assert len(ip_options) % 4 == 0
        ihl = 5 + len(ip_options) // 4
        head = struct.pack("!BBHHHBBH4s4s", 0x40 | ihl, 0, ihl * 4 + len(udp), 0,
                           0x2000 if more_fragments else 0, 64, 17, 0, _ip4(src), _ip4(dst)) + ip_options
        ip = head[:10] + struct.pack("!H", _checksum(head)) + head[12:]
    ether = HOST_MAC + SENSOR_MAC
    if vlan is not None:
        ether += struct.pack("!HH", 0x8100, vlan)
    return ether + struct.pack("!H", ether_type) + ip + udp


def cooked(frame: bytes) -> bytes:
    """The same packet as tcpdump -i any writes it (Linux cooked capture v1: a 16-byte header in
    place of the 14-byte Ethernet one)."""
    return struct.pack("!HHH8sH", 0, 1, 6, SENSOR_MAC + b"\x00\x00", struct.unpack("!H", frame[12:14])[0]) \
        + frame[14:]


def write_pcap(path, records, *, order: str = "<", nanosecond: bool = False,
               linktype: int = LINKTYPE_ETHERNET, snaplen: int = 262144, cut_last: int = 0) -> None:
    """Classic pcap. records: (time, frame) pairs; a frame longer than snaplen is cut (its original
    length kept). cut_last: bytes to drop from the end of the file (a capture killed mid-write)."""
    magic = 0xA1B23C4D if nanosecond else 0xA1B2C3D4
    out = bytearray(struct.pack(order + "IHHiIII", magic, 2, 4, 0, 0, snaplen, linktype))
    scale = 1_000_000_000 if nanosecond else 1_000_000
    for when, frame in records:
        sec = int(when)
        frac = int(round((when - sec) * scale))
        if frac >= scale:
            sec, frac = sec + 1, frac - scale
        data = frame[:snaplen]
        out += struct.pack(order + "IIII", sec, frac, len(data), len(frame)) + data
    Path(path).write_bytes(bytes(out[:len(out) - cut_last]) if cut_last else bytes(out))


def _pcapng_block(order: str, block_type: int, body: bytes) -> bytes:
    body += b"\x00" * (-len(body) % 4)
    total = 12 + len(body)
    return struct.pack(order + "II", block_type, total) + body + struct.pack(order + "I", total)


def write_pcapng(path, records, *, order: str = "<", linktypes=(LINKTYPE_ETHERNET,),
                 interface_of=lambda index: 0) -> None:
    """pcapng: one section, one interface description per link type (microsecond timestamps, the
    default resolution), an enhanced packet block per record."""
    out = bytearray(_pcapng_block(order, 0x0A0D0D0A,
                                  struct.pack(order + "IHHq", 0x1A2B3C4D, 1, 0, -1)))
    for linktype in linktypes:
        out += _pcapng_block(order, 1, struct.pack(order + "HHI", linktype, 0, 262144))
    for index, (when, frame) in enumerate(records):
        usec = int(round(when * 1_000_000))
        out += _pcapng_block(order, 6, struct.pack(order + "IIIII", interface_of(index), usec >> 32,
                                                   usec & 0xFFFFFFFF, len(frame), len(frame)) + frame)
    Path(path).write_bytes(bytes(out))


# --- the captures -------------------------------------------------------------------------------


def helios_packets(frames: float, *, start_packet: int = 0, rpm: int = 600, t0: float = T0,
                   difop: bool = True):
    """(time, kind, payload) of an RS-Helios capture `frames` rotations long that starts at MSOP
    packet `start_packet` of a rotation: kind 0 MSOP, 1 DIFOP. A DIFOP packet comes first and then
    once a second, as the sensor sends it. 600 rpm: 150 packets a rotation, 10 Hz; 1200 rpm: 75
    packets, 20 Hz."""
    step = rp.HELIOS_STEP * rpm // 600
    per_round = 36000 // step // rp.HELIOS_BLOCKS
    dt = rp.HELIOS_BLOCK_DURATION * rp.HELIOS_BLOCKS
    templates = [bytearray(rp.helios_msop(p, 0.0, step)) for p in range(per_round)]
    out = []
    if difop:
        out.append((t0, 1, rp.helios_difop(rpm)))
    total = int(round(frames * per_round))
    next_difop = 1.0
    for i in range(total):
        when = t0 + (i + 1) * dt
        if difop and when - t0 >= next_difop:
            out.append((when - dt / 2, 1, rp.helios_difop(rpm)))
            next_difop += 1.0
        pkt = templates[(start_packet + i) % per_round]
        pkt[20:30] = rp._utc(when)
        out.append((when, 0, bytes(pkt)))
    return out


def m1_packets(frames: int, *, t0: float = T0, difop: bool = True):
    """(time, kind, payload) of an RS-LiDAR-M1 capture of whole frames (630 packets each, 10 Hz)."""
    out = []
    if difop:
        out.append((t0, 1, rp.m1_difop()))
    dt = 0.1 / rp.M1_PACKETS
    for f in range(frames):
        for seq in range(1, rp.M1_PACKETS + 1):
            when = t0 + (f * rp.M1_PACKETS + seq) * dt
            out.append((when, 0, rp.m1_msop(seq, when)))
    return out


def frames_of(packets, data_port: int = 6699, device_port: int = 7788, **wrap):
    """(time, Ethernet frame) records from (time, kind, payload) packets."""
    return [(when, udp_frame(payload, device_port if kind else data_port,
                             src_port=device_port if kind else data_port, **wrap))
            for when, kind, payload in packets]


def write_fixtures(directory) -> None:
    """The small captures the regression goldens and the unit tests read, the same bytes every
    time. Twelve RS-Helios MSOP packets and one DIFOP packet unless the name says otherwise."""
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    helios = helios_packets(12 / 150)
    plain = frames_of(helios)
    write_pcap(directory / "helios.pcap", plain)
    write_pcapng(directory / "helios.pcapng", plain)
    write_pcap(directory / "helios-ns-be.pcap", plain, order=">", nanosecond=True)
    write_pcap(directory / "helios-6700.pcap", frames_of(helios, 6700, 7789))
    write_pcap(directory / "helios-nodifop.pcap", frames_of(helios_packets(12 / 150, difop=False)))
    write_pcap(directory / "helios-difop-7789.pcap", frames_of(helios, 6699, 7789))
    write_pcap(directory / "helios-cooked.pcap", [(t, cooked(f)) for t, f in plain],
               linktype=LINKTYPE_LINUX_SLL)
    write_pcap(directory / "helios-vlan.pcap", frames_of(helios, vlan=100))
    write_pcap(directory / "helios-snap.pcap", plain, snaplen=96)
    write_pcap(directory / "helios-ipv6.pcap", frames_of(helios, ipv6=True))
    write_pcap(directory / "helios-two-sensors.pcap",
               sorted(plain + frames_of(helios, src="192.168.1.201"), key=lambda r: r[0]))
    write_pcapng(directory / "helios-two-links.pcapng", plain,
                 linktypes=(LINKTYPE_ETHERNET, LINKTYPE_LINUX_SLL))
    write_pcap(directory / "m1-nodifop.pcap", frames_of(m1_packets(1, difop=False)[:12]))
    (directory / "notes.pcap").write_bytes(b"this is not a capture file\n")
    for path in directory.iterdir():
        os.chmod(path, 0o644)
    os.chmod(directory, 0o755)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("out", nargs="?")
    ap.add_argument("--fixtures")
    ap.add_argument("--model", choices=("RSHELIOS", "RSM1"), default="RSHELIOS")
    ap.add_argument("--frames", type=float, default=30)
    ap.add_argument("--start-packet", type=int, default=0)
    ap.add_argument("--rpm", type=int, choices=(600, 1200), default=600)
    ap.add_argument("--format", choices=("pcap", "pcapng"), default="pcap")
    ap.add_argument("--data-port", type=int, default=6699)
    ap.add_argument("--device-port", type=int, default=7788)
    ap.add_argument("--no-difop", action="store_true")
    args = ap.parse_args()
    if args.fixtures:
        write_fixtures(args.fixtures)
        return 0
    if not args.out:
        ap.error("OUT or --fixtures is required")
    if args.model == "RSHELIOS":
        packets = helios_packets(args.frames, start_packet=args.start_packet, rpm=args.rpm,
                                 difop=not args.no_difop)
    else:
        packets = m1_packets(int(args.frames), difop=not args.no_difop)
    records = frames_of(packets, args.data_port, args.device_port)
    (write_pcapng if args.format == "pcapng" else write_pcap)(args.out, records)
    os.chmod(args.out, 0o644)
    span = records[-1][0] - records[0][0]
    print(f"{args.out}: {len(records)} records, {span:.3f} s, {args.model}, {args.format}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
