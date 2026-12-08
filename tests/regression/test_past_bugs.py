"""Past bugs: each check passes on this checkout and fails on the released v1.5.18 files (this
fork's tag v1.5.18 = 2205e8b, read with git show; the regression job fetches full history)."""

from __future__ import annotations

import re
import subprocess
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
RELEASED = "2205e8b1ef6994c7043b6c9ecdc5515c2cc1c6ed"  # fork tag v1.5.18 (not the vendor's v1.5.18)


def released(path: str) -> str:
    try:
        return subprocess.run(["git", "-C", str(REPO), "show", f"{RELEASED}:{path}"], check=True,
                              capture_output=True, text=True).stdout
    except subprocess.CalledProcessError:
        pytest.skip(f"{RELEASED[:7]} not in this clone (fetch full history)")


def current(path: str) -> str:
    return (REPO / path).read_text()


# 1. docker stop: SIGTERM did not end the node. rclcpp's SIGTERM handler shuts the ROS context down
#    but main() waits on a condition variable only sigHandler notifies, and only SIGINT was bound to
#    it; as PID 1 the node then sat until Docker's SIGKILL (exit 137).
def sigterm_bound(source: str) -> bool:
    main = source[source.index("int main("):]
    bind = main.find("signal(SIGTERM, sigHandler)")
    init = main.find("rclcpp::init(")
    return 0 <= bind < init


def test_sigterm_ends_the_node():
    assert sigterm_bound(current("node/rslidar_sdk_node.cpp"))
    assert not sigterm_bound(released("node/rslidar_sdk_node.cpp"))


# 2. With SIGTERM bound, the node then crashed on every stop (exit 139 in the smoke test, run
#    45026526110): rclcpp's signal handler shut ROS down from its own thread while the point cloud
#    thread was still publishing, and SourceDriver::stop() joined its thread a second time from its
#    destructor (after NodeManager's destructor had already stopped it). Now rclcpp installs no
#    handlers, main stops the driver and only then shuts ROS down, and the second join is skipped.
def clean_shutdown(node: str, source_driver: str) -> bool:
    main = node[node.index("int main("):]
    return ("rclcpp::SignalHandlerOptions::None" in main
            and 0 <= main.find("demo_ptr.reset();") < main.find("rclcpp::shutdown();")
            and "point_cloud_process_thread_.joinable()" in source_driver)


def test_stop_order_and_single_join():
    assert clean_shutdown(current("node/rslidar_sdk_node.cpp"), current("src/source/source_driver.hpp"))
    assert not clean_shutdown(released("node/rslidar_sdk_node.cpp"),
                              released("src/source/source_driver.hpp"))


# 3. Images were pushed for every push to main (and v* branches) as :main etc., from a moving
#    branch, and over an existing tag; actions were not pinned.
WORKFLOW = ".github/workflows/docker-build-push.yml"


def workflow_problems(text: str) -> list[str]:
    found = []
    on = text[text.index("\non:"):text.index("\npermissions:")]
    if "branches" in on:
        found.append("pushes images for branches")
    if "push: true" in text and "startsWith(github.ref, 'refs/tags/v')" not in text:
        found.append("pushes without a tag guard")
    if re.search(r"^\s+ref:", text, re.M):
        found.append("checks out something other than the tagged commit")
    if "already exists" not in text:
        found.append("may overwrite an existing image tag")
    for use in re.findall(r"uses:\s*(\S+)", text):
        if not re.fullmatch(r"[\w.-]+/[\w./-]+@[0-9a-f]{40}", use):
            found.append(f"action not pinned by sha: {use}")
    if "cache-to" in text:
        found.append("writes a registry cache tag")
    return found


def test_images_only_for_tags_from_the_tagged_commit():
    assert workflow_problems(current(WORKFLOW)) == []
    assert "pushes images for branches" in workflow_problems(released(WORKFLOW))


# 4. The Dockerfile cloned rs_driver's default branch when the submodule was missing, and
#    rslidar_msg unpinned: the image's code depended on the day it was built.
def dockerfile_problems(text: str) -> list[str]:
    found = []
    if "git clone https://github.com/RoboSense-LiDAR/rs_driver" in text:
        found.append("clones rs_driver's moving branch")
    if "rslidar_msg" in text and "RSLIDAR_MSG_COMMIT" not in text:
        found.append("rslidar_msg unpinned")
    return found


def test_dockerfile_builds_pinned_sources():
    assert dockerfile_problems(current("Dockerfile")) == []
    assert dockerfile_problems(released("Dockerfile")) == ["clones rs_driver's moving branch",
                                                           "rslidar_msg unpinned"]


# 5. The fork's release tag v1.5.18 had the same name as the vendor's v1.5.18 (a different commit),
#    and the vendor's tags come with every vendor merge: any v* tag pushed an image. Owner, 22 Nov
#    2026: Metrolla tags are v<vendor version>-metrolla.<n> and never reuse a vendor's tag.
def run_tag_step(text: str, tmp_path: Path, ref_name: str, ref_type: str = "tag"):
    import os

    import yaml

    job = yaml.safe_load(text)["jobs"]["build-and-push"]
    script = next(s for s in job["steps"] if s.get("id") == "tag")["run"]
    fake = tmp_path / "bin"
    fake.mkdir(exist_ok=True)
    (fake / "git").write_text("#!/bin/sh\necho 0123456789abcdef0123456789abcdef01234567\n")
    (fake / "git").chmod(0o755)
    out = tmp_path / "out"
    out.write_text("")
    env = dict(os.environ, PATH=f"{fake}:{os.environ['PATH']}", REF_TYPE=ref_type, REF_NAME=ref_name,
               GITHUB_SHA="0123456789abcdef0123456789abcdef01234567", GITHUB_OUTPUT=str(out))
    proc = subprocess.run(["bash", "-e", "-c", script], env=env, capture_output=True, text=True)
    return proc.returncode, out.read_text(), proc.stderr


def test_image_tags_never_reuse_a_vendor_tag(tmp_path):
    for good in ("v1.5.20-metrolla.1", "v1.5.20-metrolla.12"):
        code, out, err = run_tag_step(current(WORKFLOW), tmp_path, good)
        assert code == 0, (good, err)
        assert out == f"tag={good}\n"
    for bad in ("v1.5.18", "v1.5.20", "v1.5.20-metrolla", "v1.5.20-metrolla.0", "v1.5.20-metrolla.1-rc"):
        code, out, err = run_tag_step(current(WORKFLOW), tmp_path, bad)
        assert code == 1 and out == "", bad
        assert "v<vendor version>-metrolla.<n>" in err
    # The released workflow pushed an image for the vendor's own tag name.
    released_text = released(WORKFLOW).replace("${{ github.ref_name }}", "$REF_NAME")
    code, out, _ = run_tag_step(released_text, tmp_path, "v1.5.20")
    assert code == 0 and out == "tag=v1.5.20\n"


# Recording playback (RECORDING_FILE, v1.5.20-metrolla.2). The image before it (this fork's tag
# v1.5.20-metrolla.1) had none of it; each check below fails on that tag's files.
BEFORE_RECORDING = "6a34611"  # fork tag v1.5.20-metrolla.1


def before_recording(path: str) -> str:
    try:
        return subprocess.run(["git", "-C", str(REPO), "show", f"{BEFORE_RECORDING}:{path}"], check=True,
                              capture_output=True, text=True).stdout
    except subprocess.CalledProcessError:
        pytest.skip(f"{BEFORE_RECORDING} not in this clone (fetch full history)")


# 6. RECORDING_* in legacy mode: handled exactly as the legacy image handles any variable it does
#    not know, i.e. passed to the image's command untouched; nothing of the contract runs.
def test_recording_variables_do_nothing_in_legacy_mode():
    import sys
    sys.path.insert(0, str(REPO / "tests" / "legacy"))
    import harness
    env = {"ROS_LOCALHOST_ONLY": "1", "RECORDING_FILE": "/var/lib/metrolla/recordings/east.pcap",
           "RECORDING_FORMAT": "pcap", "RECORDING_LOOP": "0", "RECORDING_STAMPS": "recorded",
           "RECORDING_STATE_FILE": "/run/metrolla/recording-state/east.json"}
    with_them = harness.run(REPO / "ros_entrypoint.sh", env, harness.DEFAULT_ARGV)
    released_script = REPO / "tests" / "legacy" / "ros_entrypoint-v1.5.18.sh"
    assert with_them == harness.run(released_script, env, harness.DEFAULT_ARGV)
    assert with_them["exec"]["argv"] == ["ros2", "launch", "rslidar_sdk", "start.py"]
    for name, value in env.items():
        assert with_them["exec"]["env"][name] == value


# 7. The driver never starts on a recording it cannot read. Before, with the vendor's msg_source 3
#    set by hand, a missing file ended the node with "Driver Initialize Error" (exit 255, a restart
#    loop), a capture taken with tcpdump -i any or without the DIFOP port ran for ever with no
#    cloud. Now every refused recording case ends `run` with exit 1 and one line, before the node.
def test_the_driver_never_starts_on_a_recording_it_cannot_read(monkeypatch, capsys, tmp_path):
    from contract_run import read_case, rslidar_env
    started = []
    monkeypatch.setattr(rslidar_env.os, "execve", lambda *args: started.append(args))
    cases = sorted((REPO / "tests" / "regression" / "cases").glob("refused-recording-*.env"))
    assert len(cases) >= 14
    for case in cases:
        env = read_case(case)
        env["RSLIDAR_RUN_DIR"] = str(tmp_path / case.stem)
        assert rslidar_env.main(["run"], env) == 1, case.stem
        err = capsys.readouterr().err
        assert err.startswith("rslidar-driver: refusing to start: "), case.stem
        assert not (tmp_path / case.stem).exists(), case.stem
    assert started == []
    assert "RECORDING_FILE" not in before_recording("docker/rslidar_env.py")


# 8. rs_driver's pcap reader plays 10 frames a second at pcap_rate 1 whatever the capture's own
#    rate (a fixed 100 ms / pcap_rate per frame; the records' times are never read), so a capture
#    of a sensor at 20 Hz played at half speed. The node now measures the frame period from the
#    packets' own clock before it plays and sets the rate (tests/unit/test_recording_play.py plays
#    both); the end of a single play is logged once and the loops are counted.
def node_paces_a_recording(source_driver: str) -> bool:
    return ("metrolla::ProbeRecording(driver_param)" in source_driver
            and "driver_param.input_param.pcap_rate = probe.pcap_rate;" in source_driver
            and "metrolla::RecordingState::Get().OnRewind();" in source_driver
            and "metrolla::RecordingState::Get().OnFileEnd();" in source_driver)


def test_the_node_plays_a_recording_at_its_own_frame_rate():
    assert node_paces_a_recording(current("src/source/source_driver.hpp"))
    assert not node_paces_a_recording(before_recording("src/source/source_driver.hpp"))
    reader = current("src/rs_driver/src/rs_driver/driver/input/input_pcap.hpp")
    assert "millisec_to_delay_ = (uint64_t)(DELAY_CALC_BASE / play_rate_);" in reader
