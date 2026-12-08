"""Unit tier: the node's part of recording playback (C++, no ROS): the playback state
(src/manager/recording_state.hpp), compiled with the host's C++ compiler and driven by
tests/recording/recording_state_test.cpp, and where the vendor's code calls it."""

from __future__ import annotations

import json
import os
import shutil
import subprocess

import pytest

from contract_run import REPO

HEADER = REPO / "src" / "manager" / "recording_state.hpp"
NODE = (REPO / "node" / "rslidar_sdk_node.cpp").read_text()
SOURCE = (REPO / "src" / "source" / "source_driver.hpp").read_text()
STARTED = "2026-12-04T23:10:05Z"


@pytest.fixture(scope="module")
def binary(tmp_path_factory):
    compiler = shutil.which(os.environ.get("CXX", "g++")) or shutil.which("c++")
    if compiler is None:
        pytest.fail("no C++ compiler (g++) on this runner: the state writer cannot be tested")
    out = tmp_path_factory.mktemp("cpp") / "recording_state_test"
    subprocess.run([compiler, "-std=c++17", "-Wall", "-Wextra", "-Werror", "-I", str(REPO / "src"),
                    str(REPO / "tests/recording/recording_state_test.cpp"), "-o", str(out), "-lpthread"],
                   check=True)
    return out


def steps_of(binary, directory):
    run = subprocess.run([str(binary), str(directory)], check=True, capture_output=True, text=True)
    lines = run.stdout.splitlines()
    return {line.split(" ", 1)[0]: line.split(" ", 1)[1] for line in lines if " " in line}, lines, run.stderr


def test_state_file_sequence(binary, tmp_path):
    steps, lines, stderr = steps_of(binary, tmp_path)
    assert stderr == ""
    # Off unless the node plays a recording under the contract.
    assert steps["disabled"] == "none enabled=0 ended=0"
    # A loop: nothing before the first (the contract wrote the first state), then one write per
    # loop, at most once a second.
    assert steps["no-loop-yet"] == "none"
    assert json.loads(steps["after-loop-1"]) == {"state": "playing", "loops_done": 1, "started_at": STARTED}
    assert json.loads(steps["rate-limited"])["loops_done"] == 1
    assert json.loads(steps["after-a-second"])["loops_done"] == 2
    burst, _, rest = steps["burst"].rpartition(" loops=")
    assert json.loads(burst) == {"state": "playing", "loops_done": 5, "started_at": STARTED}
    assert rest == "5 ended=0"
    # A single play: not ended while clouds still come, then ended once, with one play counted.
    assert steps["before-quiet"] == "none ended=0"
    assert json.loads(steps["ended"]) == {"state": "ended", "loops_done": 1, "started_at": STARTED,
                                          "ended_at": "2026-12-07T23:11:05Z"}
    assert steps["still-ended"] == steps["ended"]
    assert steps["no-file"] == "ended=1"
    # The line the host looks for: exactly that text, once per play that ended (two here).
    assert lines.count("recording ended (played once)") == 2
    assert steps["rfc3339"] == "1970-01-01T00:00:00Z"
    assert sorted(p.name for p in tmp_path.iterdir()) == ["loop.json", "once.json"]  # no temporary left
    assert oct((tmp_path / "once.json").stat().st_mode & 0o777) == "0o644"


def test_unwritable_directory_is_reported_once_and_does_not_stop(binary, tmp_path):
    if os.getuid() == 0:
        pytest.skip("root writes anywhere")
    directory = tmp_path / "ro"
    directory.mkdir()
    directory.chmod(0o555)
    try:
        steps, lines, stderr = steps_of(binary, directory)
    finally:
        directory.chmod(0o755)
    # One line per state file that could not be written (loop.json, once.json), not one per write.
    assert stderr.count("rslidar-driver: cannot write the recording state file") == 2
    assert lines.count("recording ended (played once)") == 2 and steps["no-file"] == "ended=1"


def test_the_writer_is_atomic_in_the_same_directory():
    text = HEADER.read_text()
    assert 'const std::string tmp = dir + "/." + base' in text
    assert "fsync(fileno(out))" in text and "std::rename(tmp.c_str(), path_.c_str())" in text


def test_the_node_uses_it_only_for_a_recording_under_the_contract():
    assert 'declare_parameter<bool>("metrolla_recording", false)' in NODE
    assert 'declare_parameter<std::string>("recording_state_file", "")' in NODE
    assert 'std::getenv("METROLLA_RECORDING_STARTED_AT")' in NODE
    # Only a pcap source with the parameter on; live and legacy never reach the Metrolla code.
    assert ("metrolla_recording_ = (src_type_ == SourceType::MSG_FROM_PCAP) && "
            "metrolla::RecordingState::Get().Enabled();") in SOURCE
    assert ", metrolla_recording_(false)" in SOURCE
    guard = SOURCE[SOURCE.index("inline void SourceDriver::putException"):]
    assert guard.index("if (metrolla_recording_)") < guard.index("ERRCODE_PCAPREPEAT") < \
        guard.index("ERRCODE_PCAPEXIT") < guard.index("switch (msg.error_code_type)")
    # The vendor's own lines for everything else are still there.
    assert "RS_INFO << msg.toString() << RS_REND;" in guard


def test_a_file_the_decoder_makes_no_cloud_of_is_refused_before_anything_is_published():
    probe = SOURCE.index("metrolla::ProbeRecording(driver_param)")
    assert probe < SOURCE.index("driver_ptr_.reset(new lidar::LidarDriver<LidarPointCloudMsg>());")
    refusal = SOURCE[probe:SOURCE.index("driver_param.print();")]
    assert "if (probe.clouds == 0)" in refusal and "rslidar-driver: refusing to start: RECORDING_FILE='" in refusal
    assert "_exit(1);" in refusal
    assert "driver_param.input_param.pcap_rate = probe.pcap_rate;" in refusal
