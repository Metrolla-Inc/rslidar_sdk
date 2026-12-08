"""Unit tier: what rs_driver's own pcap reader and decoder make of a capture, run the way the node
runs them before it plays a recording (src/source/recording_probe.hpp, driven by
tests/recording/recording_probe_test.cpp; rs_driver from the submodule, libpcap, no ROS).

This is the proof behind the capture check in docker/rslidar_env.py: the reader really reads
pcapng and the other classic pcap variants, and really makes nothing of the captures the check
refuses. It also pins the pacing fact the node works around: the reader plays 10 frames a second
whatever the capture's own rate, so the node measures the frame period first.

Synthetic captures only (docker/smoke/robosense_pcap.py): RS-Helios at 10 and 20 Hz, RS-LiDAR-M1.
"""

from __future__ import annotations

import os
import shutil
import subprocess
import sys

import pytest

import robosense_pcap as cap
from contract_run import REPO

SOURCE = REPO / "tests" / "recording" / "recording_probe_test.cpp"
# The definitions rslidar_sdk's CMakeLists.txt gives the node (point type XYZI, DIFOP parsing).
FLAGS = ["-std=c++17", "-O1", "-DPOINT_TYPE_XYZI", "-DENABLE_DIFOP_PARSE", "-DENABLE_MODIFY_RECVBUF"]


# Extra compiler flags, for a machine where rs_driver needs help to build (it is written for Linux).
EXTRA_FLAGS = os.environ.get("RSLIDAR_TEST_CXXFLAGS", "").split()


def _why_not() -> str | None:
    if not sys.platform.startswith("linux") and not EXTRA_FLAGS:
        return "rs_driver builds on Linux only"
    if shutil.which(os.environ.get("CXX", "g++")) is None:
        return "no g++"
    if not EXTRA_FLAGS and not any(os.path.exists(p) for p in ("/usr/include/pcap.h",
                                                               "/usr/include/pcap/pcap.h")):
        return "no libpcap headers (apt-get install libpcap-dev)"
    return None


@pytest.fixture(scope="module")
def probe(tmp_path_factory):
    why = _why_not()
    if why:
        if os.environ.get("CI"):
            pytest.fail(f"the reader tests must run in CI: {why}")
        pytest.skip(why)
    exe = tmp_path_factory.mktemp("probe") / "recording_probe_test"
    subprocess.run([shutil.which(os.environ.get("CXX", "g++")), *FLAGS, *EXTRA_FLAGS, "-I", str(REPO / "src"),
                    "-I", str(REPO / "src" / "rs_driver" / "src"), str(SOURCE), "-o", str(exe),
                    "-lpcap", "-lpthread"], check=True, capture_output=True, text=True)
    directory = tmp_path_factory.mktemp("captures")

    def run(name: str, records=None, lidar_type: str = "RSHELIOS", msop: int = 6699, difop: int = 7788,
            **kw) -> dict:
        path = directory / name
        if records is not None:
            (cap.write_pcapng if name.endswith(".pcapng") else cap.write_pcap)(path, records, **kw)
        out = subprocess.run([str(exe), "probe", lidar_type, str(path), str(msop), str(difop)],
                             check=True, capture_output=True, text=True, timeout=120).stdout
        line = [text for text in out.splitlines() if text.startswith("PROBE ")][-1]
        head, _, reported = line[len("PROBE "):].partition(" reported=[")
        fields = dict(item.split("=") for item in head.split())
        return {"opened": fields["opened"] == "1", "clouds": int(fields["clouds"]),
                "file_end": fields["file_end"] == "1", "period": float(fields["period"]),
                "delay_ms": int(fields["delay_ms"]), "pcap_rate": float(fields["pcap_rate"]),
                "reported": reported.rstrip("]")}

    run.exe = exe
    return run


HELIOS = cap.helios_packets(20, start_packet=40)  # 2 s at 10 Hz, starting inside a rotation
HELIOS_20HZ = cap.helios_packets(30, start_packet=10, rpm=1200)  # 1.5 s at 20 Hz


def test_rate_arithmetic(probe):
    out = subprocess.run([str(probe.exe), "math"], check=True, capture_output=True, text=True).stdout
    lines = [line for line in out.splitlines() if line.startswith("MATH ")]
    assert lines[0] == "MATH delays 10..1000 ok"
    # median spacing without the first cloud; 0 where it cannot be judged or is outside 10 ms..1 s
    assert lines[1] == "MATH period 0.1 0.05 0 0 0 0 0.1"


def test_classic_pcap_is_read_and_the_frame_period_measured(probe):
    got = probe("helios.pcap", cap.frames_of(HELIOS))
    assert got["opened"] and 14 <= got["clouds"] <= 20  # the pass stops once it has 14 clouds
    assert got["period"] == pytest.approx(0.100008, abs=2e-5)  # 1800 blocks of 55.56 us
    assert got["delay_ms"] == 100 and got["pcap_rate"] == pytest.approx(100 / 100.5, rel=1e-5)


def test_a_20_hz_capture_is_measured_as_20_hz(probe):
    """rs_driver alone would play it at 10 frames a second (pcap_rate 1 = 100 ms a frame)."""
    got = probe("helios-20hz.pcap", cap.frames_of(HELIOS_20HZ))
    assert got["clouds"] >= 14 and got["period"] == pytest.approx(0.050004, abs=2e-5)
    assert got["delay_ms"] == 50 and got["pcap_rate"] == pytest.approx(100 / 50.5, rel=1e-5)


def test_pcapng_is_read(probe):
    """RECORDING_FORMAT=pcapng is accepted because libpcap, which rs_driver reads with, reads it."""
    got = probe("helios.pcapng", cap.frames_of(HELIOS))
    assert got["opened"] and got["clouds"] >= 14 and got["delay_ms"] == 100


@pytest.mark.parametrize("name,kw", [
    ("ns.pcap", {"nanosecond": True}), ("be.pcap", {"order": ">"}),
    ("ns-be.pcap", {"order": ">", "nanosecond": True}),
])
def test_the_other_classic_variants_are_read(probe, name, kw):
    got = probe(name, cap.frames_of(HELIOS), **kw)
    assert got["clouds"] >= 14 and got["delay_ms"] == 100


def test_big_endian_pcapng_is_read(probe):
    assert probe("be.pcapng", cap.frames_of(HELIOS), order=">")["clouds"] >= 14


def test_other_ports(probe):
    frames = cap.frames_of(HELIOS, 6700, 7789)
    assert probe("ports.pcap", frames, msop=6700, difop=7789)["clouds"] >= 14
    assert probe("ports.pcap", msop=6699, difop=7788)["clouds"] == 0  # the filter is by port


def test_m1_needs_no_difop(probe):
    got = probe("m1.pcap", cap.frames_of(cap.m1_packets(6, difop=False)), lidar_type="RSM1")
    assert got["clouds"] >= 5 and got["delay_ms"] == 100 and got["file_end"]


def test_a_short_file_ends_and_still_gives_its_clouds(probe):
    got = probe("short.pcap", cap.frames_of(cap.helios_packets(3)))
    assert got["file_end"] and got["clouds"] == 2  # the last rotation has no packet after it to end it
    assert got["delay_ms"] == 0 and got["pcap_rate"] == 1.0  # too few clouds to measure: 10 Hz


def test_a_last_record_cut_short_is_the_end_of_the_file(probe):
    got = probe("cut.pcap", cap.frames_of(cap.helios_packets(6)), cut_last=100)
    assert got["file_end"] and got["clouds"] == 5


# ---- what the capture check refuses: the reader makes no cloud of it


def test_no_difop_no_cloud(probe):
    got = probe("nodifop.pcap", cap.frames_of(cap.helios_packets(20, difop=False)))
    assert got["opened"] and got["file_end"] and got["clouds"] == 0


def test_wrong_model_no_cloud(probe):
    got = probe("helios.pcap", lidar_type="RS16")
    assert got["clouds"] == 0 and "ERRCODE_WRONGMSOP" in got["reported"]


@pytest.mark.parametrize("name,frames,kw", [
    ("cooked.pcap", [(t, cap.cooked(f)) for t, f in cap.frames_of(HELIOS)], {"linktype": 113}),
    ("vlan.pcap", cap.frames_of(HELIOS, vlan=100), {}),
    ("ipv6.pcap", cap.frames_of(HELIOS, ipv6=True), {}),
    ("ipopt.pcap", cap.frames_of(HELIOS, ip_options=b"\x01\x01\x01\x01"), {}),
], ids=["linux cooked capture", "vlan tag", "ipv6", "ipv4 options"])
def test_frames_the_reader_cannot_place_give_no_cloud(probe, name, frames, kw):
    got = probe(name, frames, **kw)
    assert got["opened"] and got["clouds"] == 0


def test_not_a_capture_is_not_opened(probe, tmp_path):
    got = probe("notes.pcap")  # does not exist
    assert not got["opened"] and got["clouds"] == 0
