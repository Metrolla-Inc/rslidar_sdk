"""Unit tier: a capture played through the node's own source (src/source/source_driver.hpp with
rs_driver's reader and decoder, no ROS; tests/recording/recording_play_test.cpp) from the file the
contract renders: the real cloud rate, the stamps, the loop, the end of a single play and the state
file. The smoke tier repeats this in the built image, on the ROS topic.

Synthetic captures only (docker/smoke/robosense_pcap.py): RS-Helios at 10 and 20 Hz.
"""

from __future__ import annotations

import json
import os
import shutil
import subprocess
import time

import pytest
import yaml

import robosense_pcap as cap
import robosense_packets as rp
from contract_run import REPO, rslidar_env as r
from test_recording_reader import EXTRA_FLAGS, FLAGS, _why_not

SOURCE = REPO / "tests" / "recording" / "recording_play_test.cpp"
VENDOR = (REPO / "config" / "config.yaml").read_text()
WHOLE = rp.HELIOS_POINTS_PER_ROUND  # 57600 points in a whole rotation at 600 rpm


@pytest.fixture(scope="module")
def play(tmp_path_factory):
    why = _why_not()
    if why is None and not EXTRA_FLAGS and not os.path.exists("/usr/include/yaml-cpp/yaml.h"):
        why = "no yaml-cpp headers (apt-get install libyaml-cpp-dev)"
    if why:
        if os.environ.get("CI"):
            pytest.fail(f"the playback tests must run in CI: {why}")
        pytest.skip(why)
    exe = tmp_path_factory.mktemp("play") / "recording_play_test"
    subprocess.run([shutil.which(os.environ.get("CXX", "g++")), *FLAGS, *EXTRA_FLAGS, "-I", str(REPO / "src"),
                    "-I", str(REPO / "src" / "rs_driver" / "src"), str(SOURCE), "-o", str(exe),
                    "-lyaml-cpp", "-lpcap", "-lpthread"], check=True, capture_output=True, text=True)
    work = tmp_path_factory.mktemp("captures")

    def run(name: str, records, seconds: float, *, recording: bool = True, state: bool = False, **env):
        """Render the contract's config for the capture, play it, return what came out."""
        path = work / name
        (cap.write_pcapng if name.endswith(".pcapng") else cap.write_pcap)(path, records)
        fmt = "pcapng" if name.endswith(".pcapng") else "pcap"
        s = r.parse({"LIDAR_MODEL": "rshelios", "RECORDING_FILE": r.RECORDINGS_DIR + name,
                     "RECORDING_FORMAT": fmt, **env})
        doc = yaml.safe_load(r.render(s, VENDOR))
        assert doc["lidar"][0]["driver"]["pcap_path"] == r.RECORDINGS_DIR + name
        doc["lidar"][0]["driver"]["pcap_path"] = str(path)  # where the file is on this machine
        config = work / (name + ".yaml")
        config.write_text(yaml.safe_dump(doc))
        state_file = work / (name + ".state.json")
        if state_file.exists():
            state_file.unlink()
        argv = [str(exe), str(config), str(seconds), "1" if recording else "0"]
        if state:
            argv.append(str(state_file))
        started = time.time()
        done = subprocess.run(argv, capture_output=True, text=True, timeout=120)
        clouds = [tuple(float(x) for x in line.split()[1:]) for line in done.stdout.splitlines()
                  if line.startswith("CLOUD ")]
        return {"code": done.returncode, "out": done.stdout, "err": done.stderr, "started": started,
                "clouds": clouds,  # (wall time, stamp, points, height, width)
                "state": json.loads(state_file.read_text()) if state_file.exists() else None}

    return run


def rate_of(clouds) -> float:
    """Clouds a second by arrival, first to last."""
    return (len(clouds) - 1) / (clouds[-1][0] - clouds[0][0])


def test_a_10_hz_capture_plays_at_10_hz_in_a_loop_with_host_stamps(play):
    """2 s of capture played for 7 s: the clouds keep coming past the end of the file, at the
    sensor's rate, stamped with the host clock, never going backwards. The file starts and ends
    inside a rotation, at different angles, as a real capture does."""
    got = play("helios.pcap", cap.frames_of(cap.helios_packets(20.4, start_packet=40)), 7.0, state=True)
    clouds = got["clouds"]
    assert got["code"] == 0
    assert 8.0 <= rate_of(clouds) <= 12.0, rate_of(clouds)
    assert len(clouds) > 45  # more than the 21 clouds one play of the file gives
    stamps = [c[1] for c in clouds]
    assert all(b > a for a, b in zip(stamps, stamps[1:])), "stamps went backwards"
    # The host clock, now. Not the first cloud: rs_driver stamps the part-rotation it starts with
    # 0 (its first-point time is set at the first frame boundary), live as well as from a file.
    assert all(-0.5 < wall - stamp < 0.5 for wall, stamp, *_ in clouds[1:])
    assert got["started"] - 1 < stamps[1] < got["started"] + 5
    # Whole rotations, organised as live (32 lasers x 1800 blocks), but for the two clouds at each
    # seam (the end of the file up to its last packet, the start of the file from its first) and
    # the first cloud.
    whole = [c for c in clouds if c[2] == WHOLE]
    partial = sorted({int(c[2]) for c in clouds if c[2] != WHOLE})
    assert partial == sorted([(150 - 40) * 384, (40 + 60) * 384]), partial  # the file's start; its end
    assert len(whole) >= len(clouds) - 2 * 4 - 1
    assert all((c[3], c[4]) == (32, 1800) for c in whole)
    # The loops are counted and written; nothing says the play ended.
    assert got["state"]["state"] == "playing" and got["state"]["loops_done"] >= 2
    assert got["state"]["started_at"] == "2026-12-04T23:10:05Z" and "ended_at" not in got["state"]
    assert "DONE loops=" in got["out"] and "ended=0" in got["out"]
    assert "recording ended" not in got["out"]
    assert "frame period 100.0" in got["out"] and "playing one frame every 100 ms" in got["out"]
    assert "Info_PcapRepeat" not in got["out"]  # no log line per loop


def test_a_20_hz_capture_plays_at_20_hz(play):
    frames = cap.frames_of(cap.helios_packets(40, rpm=1200))
    got = play("helios-20hz.pcap", frames, 5.0)
    assert 16.0 <= rate_of(got["clouds"]) <= 24.0, rate_of(got["clouds"])
    assert "playing one frame every 50 ms" in got["out"]
    assert max(c[2] for c in got["clouds"]) == WHOLE // 2  # 900 blocks a rotation at 1200 rpm


def test_without_the_node_parameter_the_vendor_plays_10_frames_a_second(play):
    """What rs_driver does alone (legacy mode with msg_source 3): 100 ms a frame at pcap_rate 1
    whatever the capture, and a log line per loop. This is why the node measures the rate."""
    frames = cap.frames_of(cap.helios_packets(40, rpm=1200))
    got = play("helios-20hz-vendor.pcap", frames, 5.0, recording=False, state=True)
    assert 8.0 <= rate_of(got["clouds"]) <= 12.0, rate_of(got["clouds"])
    assert "Info_PcapRepeat" in got["out"] and "rslidar-driver: recording" not in got["out"]
    assert got["state"] is None and "DONE loops=0 ended=0" in got["out"]


def test_recorded_stamps_are_the_packets_own_time(play):
    frames = cap.frames_of(cap.helios_packets(20, start_packet=40))
    got = play("helios-recorded.pcap", frames, 4.5, RECORDING_STAMPS="recorded")
    stamps = [c[1] for c in got["clouds"]][1:]  # not the first cloud (stamped 0 by rs_driver, as live)
    assert all(cap.T0 <= s <= cap.T0 + 2.01 for s in stamps)  # inside the capture's 2 s
    assert 8.0 <= rate_of(got["clouds"]) <= 12.0
    steps = [round(b - a, 3) for a, b in zip(stamps, stamps[1:])]
    assert steps.count(0.1) >= len(steps) - 8  # the recorded spacing
    assert any(step < 0 for step in steps)  # each loop goes back in time


def test_a_single_play_ends_once_and_the_source_stays_up(play):
    """RECORDING_LOOP=0: 1 s of capture, the process watched for 4 s: the clouds stop, the end is
    logged once and written, and nothing exits or restarts the play."""
    frames = cap.frames_of(cap.helios_packets(10, start_packet=40))
    got = play("helios-once.pcap", frames, 4.0, state=True, RECORDING_LOOP="0")
    assert got["code"] == 0
    assert got["out"].splitlines().count("recording ended (played once)") == 1
    assert "DONE loops=0 ended=1" in got["out"]
    assert 8 <= len(got["clouds"]) <= 10  # 0.73 + 8 whole rotations + the one the next packet would end
    assert got["clouds"][-1][0] - got["clouds"][0][0] < 1.5  # played once, not again
    state = got["state"]
    assert state["state"] == "ended" and state["loops_done"] == 1
    assert state["started_at"] == "2026-12-04T23:10:05Z"
    ended = time.mktime(time.strptime(state["ended_at"], "%Y-%m-%dT%H:%M:%SZ")) - time.timezone
    assert got["started"] - 1 <= ended <= got["started"] + 6


def test_pcapng_plays(play):
    frames = cap.frames_of(cap.helios_packets(10))
    got = play("helios.pcapng", frames, 3.0)
    assert 8.0 <= rate_of(got["clouds"]) <= 12.0 and len(got["clouds"]) > 15
    assert all(c[2] == WHOLE for c in got["clouds"][1:])  # whole rotations: the file starts at azimuth 0


def test_a_capture_the_decoder_makes_no_cloud_of_is_refused(play):
    """The capture check lets it through (RS-Helios packets, by their first bytes); the decoder,
    asked for another model, makes nothing of them: the node refuses before it publishes."""
    frames = cap.frames_of(cap.helios_packets(10))
    got = play("helios-as-rs16.pcap", frames, 2.0, LIDAR_MODEL="rs16")
    assert got["code"] == 1 and got["clouds"] == []
    lines = [line for line in got["err"].splitlines() if line.startswith("rslidar-driver:")]
    assert len(lines) == 1
    assert lines[0].startswith("rslidar-driver: refusing to start: RECORDING_FILE='")
    assert "rs_driver decoded no point cloud from it as lidar_type RS16 with MSOP port 6699 and DIFOP port 7788" \
        in lines[0]
