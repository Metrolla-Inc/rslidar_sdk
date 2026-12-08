"""Unit tier: recording playback (RECORDING_FILE, RECORDING_FORMAT, RECORDING_LOOP,
RECORDING_STAMPS, RECORDING_STATE_FILE) in docker/rslidar_env.py: the variables, the render, the
live/recording parity, the capture check and the state file, on tiny captures built here
(docker/smoke/robosense_pcap.py)."""

from __future__ import annotations

import json
import os
import re
import struct

import pytest
import yaml

import robosense_pcap as cap
from contract_run import REPO, rslidar_env as r, run

REC = r.RECORDINGS_DIR
STATE = r.STATE_DIR
VENDOR = (REPO / "config" / "config.yaml").read_text()
BASE = {"METROLLA_DRIVER_CONTRACT": "1", "LIDAR_MODEL": "rshelios",
        "RECORDING_FILE": REC + "helios.pcap", "RECORDING_FORMAT": "pcap"}
LIVE = {"METROLLA_DRIVER_CONTRACT": "1", "LIDAR_MODEL": "rshelios", "SENSOR_IP": "192.168.1.200"}


def env(**kw):
    out = dict(BASE)
    for k, v in kw.items():
        if v is None:
            out.pop(k, None)
        else:
            out[k] = v
    return out


def refused(e) -> list[str]:
    with pytest.raises(r.Refused) as exc:
        r.parse(e)
    return exc.value.problems


def rendered(e) -> dict:
    return yaml.safe_load(r.render(r.parse(e), VENDOR))


def inspected(name: str, model: str = "rshelios", data: int = 6699, device: int = 7788, fmt=None,
              limit: int = r.SCAN_BYTES):
    fmt = fmt or ("pcapng" if name.endswith(".pcapng") else "pcap")
    rec = r.Recording(file=REC + name, format=fmt, loop=True, stamps="now")
    return r.inspect_recording(rec, data, device, r.MODELS[model], limit)


def one(problems: list[str]) -> str:
    assert len(problems) == 1, problems
    assert "\n" not in problems[0]
    return problems[0]


HELIOS = cap.helios_packets(12 / 150)  # one DIFOP, twelve MSOP


def write(recordings, name: str, records, **kw) -> str:
    """A capture in the recordings directory, built by the test."""
    writer = cap.write_pcapng if name.endswith(".pcapng") else cap.write_pcap
    writer(recordings / name, records, **kw)
    return name


@pytest.fixture
def own(recordings, tmp_path, monkeypatch):
    """A recordings directory the test may write to (the session's fixtures are shared)."""
    directory = tmp_path / "recordings"
    directory.mkdir()
    for path in recordings.iterdir():
        (directory / path.name).write_bytes(path.read_bytes())
    monkeypatch.setattr(r, "RECORDINGS_FS_ROOT", str(directory) + "/")
    return directory


# ---------------------------------------------------------------- the variables


def test_recording_needs_no_sensor_ip():
    s = r.parse(BASE)
    assert s.sensor_ip is None
    rec = s.recording
    assert (rec.file, rec.format, rec.loop, rec.stamps, rec.state_file) == \
        (REC + "helios.pcap", "pcap", True, "now", None)


def test_sensor_ip_still_required_live():
    assert any(p.startswith("SENSOR_IP is not set") for p in
               refused({"METROLLA_DRIVER_CONTRACT": "1", "LIDAR_MODEL": "rshelios"}))
    assert r.parse(LIVE).recording is None


def test_sensor_ip_accepted_and_checked_with_a_recording():
    assert r.parse(env(SENSOR_IP="10.0.0.5")).sensor_ip == "10.0.0.5"
    assert any(p.startswith("SENSOR_IP=") for p in refused(env(SENSOR_IP="10.0.0")))
    # HOST_IP is still checked against it
    assert any(p.startswith("HOST_IP=") for p in refused(env(SENSOR_IP="10.0.0.5", HOST_IP="10.0.0.5")))
    assert r.parse(env(HOST_IP="10.0.0.9/24")).host_ip == "10.0.0.9/24"


@pytest.mark.parametrize("value,loop", [("1", True), ("0", False)])
def test_loop(value, loop):
    assert r.parse(env(RECORDING_LOOP=value)).recording.loop is loop


@pytest.mark.parametrize("value", ["true", "2", "yes", " 1", "01", "false"])
def test_bad_loop(value):
    assert any(p.startswith(f"RECORDING_LOOP={value!r} is not 1 or 0") for p in
               refused(env(RECORDING_LOOP=value)))


@pytest.mark.parametrize("value,fmt", [("pcap", "pcap"), ("PCAP", "pcap"), ("pcapng", "pcapng"),
                                       ("PcapNg", "pcapng")])
def test_format(value, fmt):
    assert r.parse(env(RECORDING_FORMAT=value)).recording.format == fmt


@pytest.mark.parametrize("value", ["mf4", "pcap-ng", "bag", "vynt", "cap", "pcap.gz"])
def test_other_formats_are_refused_by_name_with_the_fix(value):
    problem = one(refused(env(RECORDING_FORMAT=value)))
    assert problem.startswith(f"RECORDING_FORMAT={value!r} is not a recording format this driver reads")
    assert "accepted: pcap or pcapng" in problem and "editcap -F pcap IN OUT" in problem


def test_format_is_required_with_a_file():
    assert one(refused(env(RECORDING_FORMAT=None))).startswith(
        "RECORDING_FORMAT is not set; accepted with RECORDING_FILE: pcap or pcapng")


@pytest.mark.parametrize("value,stamps", [("now", "now"), ("recorded", "recorded"), ("NOW", "now"),
                                          ("Recorded", "recorded")])
def test_stamps(value, stamps):
    assert r.parse(env(RECORDING_STAMPS=value)).recording.stamps == stamps


@pytest.mark.parametrize("value", ["host", "sensor", "1", "live", "record"])
def test_bad_stamps(value):
    assert one(refused(env(RECORDING_STAMPS=value))).startswith(
        f"RECORDING_STAMPS={value!r} is not now or recorded")


@pytest.mark.parametrize("name", ["east.json", "a.json", "east-1_b.2.json", "A" * 123 + ".json"])
def test_state_file(name):
    assert r.parse(env(RECORDING_STATE_FILE=STATE + name)).recording.state_file == STATE + name


@pytest.mark.parametrize("value", [
    "/tmp/east.json", STATE + "east", STATE + "sub/east.json", STATE + ".east.json",
    STATE + "../east.json", "east.json", STATE + "east.json ", STATE + "é.json", STATE + ".json",
    STATE + "A" * 124 + ".json", "/run/metrolla/recording-state",
])
def test_bad_state_file(value):
    problem = one(refused(env(RECORDING_STATE_FILE=value)))
    assert problem.startswith("RECORDING_STATE_FILE=") and "is not a state file path this image writes" in problem


@pytest.mark.parametrize("name,value", [
    ("RECORDING_FORMAT", "pcap"), ("RECORDING_LOOP", "1"), ("RECORDING_STAMPS", "now"),
    ("RECORDING_STATE_FILE", STATE + "east.json"),
])
def test_recording_variables_need_a_file(name, value):
    problem = one(refused({**LIVE, name: value}))
    assert problem == (f"{name}={value!r} is set without RECORDING_FILE; accepted: unset, or together "
                       "with RECORDING_FILE")


def test_all_companions_without_a_file_are_each_named():
    problems = refused({**LIVE, "RECORDING_FORMAT": "pcap", "RECORDING_LOOP": "0",
                        "RECORDING_STAMPS": "recorded", "RECORDING_STATE_FILE": STATE + "a.json"})
    assert [p.split("=")[0] for p in problems] == ["RECORDING_FORMAT", "RECORDING_LOOP",
                                                   "RECORDING_STAMPS", "RECORDING_STATE_FILE"]


@pytest.mark.parametrize("base", [BASE, LIVE], ids=["recording", "live"])
def test_metadata_is_refused_by_name(base):
    problem = one(refused({**base, "RECORDING_METADATA": REC + "east.json"}))
    assert problem.startswith("RECORDING_METADATA='/var/lib/metrolla/recordings/east.json' is not used "
                              "by this driver; accepted: unset")
    assert "DIFOP" in problem


@pytest.mark.parametrize("value", [
    "helios.pcap", "/data/helios.pcap", "/var/lib/metrolla/recordings", "/var/lib/metrolla/recordings/",
    REC + "../helios.pcap", REC + "a/../helios.pcap", REC + "./helios.pcap", REC + "a b.pcap",
    REC + "a;b.pcap", REC + "é.pcap", REC + "a//b.pcap", REC + "a/", "/var/lib/metrolla/recordingsx/a.pcap",
    REC + "$(id).pcap", REC + "a\nb.pcap",
])
def test_bad_recording_paths(value):
    problem = one(refused(env(RECORDING_FILE=value)))
    assert problem.startswith("RECORDING_FILE=") and "is not a path this image reads" in problem
    assert f"under {REC}" in problem


def test_recording_path_length():
    ok = REC + "a" * (255 - len(REC) - 5) + ".pcap"
    assert len(ok) == 255 and r.parse(env(RECORDING_FILE=ok)).recording.file == ok
    assert one(refused(env(RECORDING_FILE=REC + "a" * (256 - len(REC) - 5) + ".pcap"))) == \
        "RECORDING_FILE is 256 characters long; accepted: at most 255 characters"


def test_subdirectories_are_accepted():
    assert r.parse(env(RECORDING_FILE=REC + "site-1/east_2026.12.08.pcap")).recording is not None


@pytest.mark.parametrize("name", ["RECORDING_FILE", "RECORDING_FORMAT", "RECORDING_LOOP",
                                  "RECORDING_STAMPS", "RECORDING_STATE_FILE"])
def test_empty_values_are_refused(name):
    assert any(p.startswith(f"{name} is set but empty; accepted: ") for p in refused(env(**{name: ""})))


@pytest.mark.parametrize("name,hint", [
    ("RECORDING_FILES", "RECORDING_FILE"), ("RECORDING_PATH", "RECORDING_FILE"),
    ("RECORDING_LOOPS", "RECORDING_LOOP"), ("RECORDING_REPEAT", "RECORDING_LOOP"),
    ("RECORDING_STAMP", "RECORDING_STAMPS"), ("RECORDING_TIMESTAMPS", "RECORDING_STAMPS"),
    ("RECORDING_STATEFILE", "RECORDING_STATE_FILE"), ("RECORDING_FORMATS", "RECORDING_FORMAT"),
])
@pytest.mark.parametrize("base", [BASE, LIVE], ids=["recording", "live"])
def test_unknown_recording_variables_are_refused_with_a_hint(name, hint, base):
    problem = one(refused({**base, name: "x"}))
    assert problem.startswith(f"{name} is not a variable this image knows (did you mean {hint}?)")


def test_unknown_recording_variable_without_a_close_name():
    assert one(refused(env(RECORDING_QQQQQQQQQQQQQQQQ="1"))).startswith(
        "RECORDING_QQQQQQQQQQQQQQQQ is not a variable this image knows; accepted: ")


def test_jumbo_model_is_refused_with_a_recording_only():
    problem = one(refused(env(LIDAR_MODEL="rsm1-jumbo")))
    assert problem.startswith("LIDAR_MODEL='rsm1-jumbo' cannot be used with RECORDING_FILE")
    assert r.parse({**LIVE, "LIDAR_MODEL": "rsm1-jumbo"}).model.lidar_type == "RSM1_JUMBO"


def test_moved_data_port_needs_device_port_as_live():
    assert any(p.startswith("DEVICE_PORT is not set and DATA_PORT=6700") for p in
               refused(env(DATA_PORT="6700")))
    s = r.parse(env(DATA_PORT="6700", DEVICE_PORT="7789"))
    assert (s.data_port, s.device_port) == (6700, 7789)


def test_which_models_need_difop():
    """rs_driver: DecoderMech (every mechanical model) reads its angles from DIFOP; of the others
    only RSEMX waits for DIFOP (the rest set angles_ready_ in their constructor)."""
    decoders = REPO / "src/rs_driver/src/rs_driver/driver/decoder"
    for model in r.MODELS_LIST:
        text = (decoders / f"decoder_{model.lidar_type.replace('RSM1_JUMBO', 'RSM1_Jumbo')}.hpp").read_text()
        mech = "public DecoderMech<T_PointCloud>" in text
        ready_at_start = re.search(r"^  this->angles_ready_ = true;$", text, re.M) is not None  # constructor
        assert model.needs_difop == (mech or not ready_at_start), model.lidar_type
        assert mech == (model.kind == "mechanical"), model.lidar_type


# ---------------------------------------------------------------- the render


def test_render_reads_the_file():
    doc = rendered(env(SENSOR_ID="east", FRAME_ID="east_lidar"))
    drv = doc["lidar"][0]["driver"]
    assert doc["common"] == {"msg_source": 3, "send_packet_ros": False, "send_point_cloud_ros": True}
    assert drv["pcap_path"] == REC + "helios.pcap"
    assert drv["pcap_repeat"] is True and drv["pcap_rate"] == 1.0
    assert drv["use_lidar_clock"] is False  # RECORDING_STAMPS now: host time
    assert (drv["lidar_type"], drv["msop_port"], drv["difop_port"]) == ("RSHELIOS", 6699, 7788)


@pytest.mark.parametrize("loop,stamps,repeat,clock", [
    ("1", "now", True, False), ("0", "now", False, False), ("1", "recorded", True, True),
    ("0", "recorded", False, True),
])
def test_render_loop_and_stamps(loop, stamps, repeat, clock):
    drv = rendered(env(RECORDING_LOOP=loop, RECORDING_STAMPS=stamps))["lidar"][0]["driver"]
    assert drv["pcap_repeat"] is repeat and drv["use_lidar_clock"] is clock


@pytest.mark.parametrize("time_mode", ["host", "sensor", "gps", "ptp"])
@pytest.mark.parametrize("stamps,clock", [("now", False), ("recorded", True)])
def test_stamps_decide_the_clock_whatever_time_mode(time_mode, stamps, clock):
    s = r.parse(env(TIME_MODE=time_mode, RECORDING_STAMPS=stamps))
    assert s.time_mode == time_mode
    text = r.render(s, VENDOR)
    assert yaml.safe_load(text)["lidar"][0]["driver"]["use_lidar_clock"] is clock
    assert f"# TIME_MODE {time_mode}: not used with a recording" in text


def test_time_mode_is_still_checked_with_a_recording():
    assert any(p.startswith("TIME_MODE='ntp' is not supported") for p in refused(env(TIME_MODE="ntp")))


def test_live_render_does_not_touch_the_reader_keys():
    live = yaml.safe_load(r.render(r.parse(LIVE), VENDOR))
    vendor = yaml.safe_load(VENDOR)
    for key in ("pcap_path", "pcap_rate", "pcap_repeat"):
        assert live["lidar"][0]["driver"][key] == vendor["lidar"][0]["driver"][key]
    assert live["common"]["msg_source"] == 1
    assert "metrolla_recording" not in " ".join(r.node_argv(r.parse(LIVE)))


def test_argv_tells_the_node_it_plays_a_recording():
    base = [r.DRIVER_NODE, "--ros-args", "-r", "__ns:=/east", "-p", "config_path:=/tmp/rslidar/config.yaml"]
    assert r.node_argv(r.parse(env(SENSOR_ID="east"))) == base + ["-p", "metrolla_recording:=true"]
    assert r.node_argv(r.parse(env(SENSOR_ID="east", RECORDING_STATE_FILE=STATE + "east.json"))) == \
        base + ["-p", "metrolla_recording:=true", "-p", f"recording_state_file:={STATE}east.json"]


def test_header_names_the_recording(recordings):
    s = r.parse(env(RECORDING_LOOP="0", RECORDING_STAMPS="recorded",
                    RECORDING_STATE_FILE=STATE + "east.json"))
    assert r.inspect(s) == []
    head = [line for line in r.render(s, VENDOR).splitlines() if line.startswith("#")][:8]
    assert head[1].endswith("SENSOR_IP not set (not contacted: the driver reads a recording)")
    assert head[2].startswith(f"# RECORDING_FILE {REC}helios.pcap (pcap, played once, then the node "
                              "stays up and publishes nothing): msg_source 3")
    assert head[3].startswith("# RECORDING_STAMPS recorded: clouds are stamped with the packets' own time")
    assert head[5] == f"# RECORDING_STATE_FILE {STATE}east.json: playback state (playing/ended, loops) written there"
    assert head[6] == ("# Found (pcap, 13 records, 17002 bytes): 12 MSOP packets to DATA_PORT 6699, "
                       "1 DIFOP packets to DEVICE_PORT 7788")


def test_check_json_has_the_recording(recordings):
    code, out, err = run(["check", "--json"], env(RECORDING_LOOP="0",
                                                  RECORDING_STATE_FILE=STATE + "east.json"))
    assert code == 0 and err == ""
    doc = json.loads(out)
    assert doc["sensor_ip"] is None
    rec = doc["recording"]
    assert {k: rec[k] for k in ("file", "format", "loop", "stamps", "state_file")} == {
        "file": REC + "helios.pcap", "format": "pcap", "loop": False, "stamps": "now",
        "state_file": STATE + "east.json"}
    assert rec["found"]["msop_packets"] == 12 and rec["found"]["difop_packets"] == 1
    assert rec["found"]["udp_destination_ports"] == {"6699": 12, "7788": 1}
    assert doc["argv"][-4:] == ["-p", "metrolla_recording:=true", "-p",
                                f"recording_state_file:={STATE}east.json"]
    assert sorted(os.listdir(r.STATE_FS_ROOT)) == []  # check writes nothing


def test_check_json_live_has_no_recording():
    code, out, _ = run(["check", "--json"], LIVE)
    assert code == 0 and json.loads(out)["recording"] is None


# ---------------------------------------------------------------- parity: a recording replays as live


def _flat(node, prefix=""):
    out = {}
    if isinstance(node, dict):
        for key, value in node.items():
            out.update(_flat(value, f"{prefix}{key}."))
    elif isinstance(node, list):
        for index, value in enumerate(node):
            out.update(_flat(value, f"{prefix}{index}."))
    else:
        out[prefix[:-1]] = node
    return out


PARITY_ENVS = [
    {},
    {"SENSOR_ID": "east"},
    {"SENSOR_ID": "east", "FRAME_ID": "east_lidar", "POINTCLOUD_TOPIC": "points"},
    {"POINTCLOUD_TOPIC": "/lidar/points", "DATA_PORT": "6700", "DEVICE_PORT": "7789"},
    {"TIME_MODE": "host", "HOST_IP": "192.168.1.102/24", "PUBLISH_SCAN": "0", "DUAL_LIDAR": "0"},
    {"RSLIDAR_RUN_DIR": "/tmp/other", "SENSOR_ID": "a1"},
]


@pytest.mark.parametrize("extra", PARITY_ENVS, ids=[",".join(e) or "minimal" for e in PARITY_ENVS])
@pytest.mark.parametrize("model", [m.key for m in r.MODELS_LIST if m.lidar_type != "RSM1_JUMBO"])
def test_a_recording_renders_as_live_except_the_recording_keys(extra, model):
    """Owner's rule: a recording replays exactly as live. Every setting the live contract renders
    is the same with RECORDING_FILE for the same sensor, except the keys that make the driver read
    a file (RECORDING_ONLY_KEYS)."""
    live_env = {**LIVE, "LIDAR_MODEL": model, **extra}
    rec_env = {**live_env, "RECORDING_FILE": REC + "east.pcap", "RECORDING_FORMAT": "pcap"}
    live, rec = r.parse(live_env), r.parse(rec_env)
    live_doc, rec_doc = (_flat(yaml.safe_load(r.render(s, VENDOR))) for s in (live, rec))
    assert live_doc.keys() == rec_doc.keys()
    different = {key for key in live_doc if live_doc[key] != rec_doc[key]}
    assert {key.rsplit(".", 1)[-1] for key in different} <= set(r.RECORDING_ONLY_KEYS)
    assert rec_doc["common.msg_source"] == 3 and live_doc["common.msg_source"] == 1
    assert rec_doc["lidar.0.driver.pcap_path"] == REC + "east.pcap"
    # Line by line: only the lines of those keys (and the comment header) differ.
    live_lines = [line for line in r.render(live, VENDOR).splitlines() if not line.startswith("#")]
    rec_lines = [line for line in r.render(rec, VENDOR).splitlines() if not line.startswith("#")]
    assert len(live_lines) == len(rec_lines)
    for a, b in zip(live_lines, rec_lines):
        if a != b:
            assert a.split(":")[0].strip() in r.RECORDING_ONLY_KEYS, (a, b)
    # Topic, frame, namespace and the node: the same.
    assert (rec.resolved_topic, rec.frame_id, rec.namespace, rec.config_path) == \
        (live.resolved_topic, live.frame_id, live.namespace, live.config_path)
    live_argv, rec_argv = r.node_argv(live), r.node_argv(rec)
    assert rec_argv[:len(live_argv)] == live_argv
    assert rec_argv[len(live_argv):] == ["-p", "metrolla_recording:=true"]
    # The keys the contract sets: the same list, the same values but for the recording's.
    live_values = {k: v for k, v, _ in r.contract_values(live)}
    rec_values = {k: v for k, v, _ in r.contract_values(rec)}
    assert set(rec_values) - set(live_values) == {"pcap_repeat", "pcap_rate", "pcap_path"}
    assert {k for k in live_values if live_values[k] != rec_values[k]} <= {"msg_source", "use_lidar_clock"}


def test_recorded_stamps_with_sensor_time_is_live_but_for_the_source():
    """TIME_MODE sensor live and RECORDING_STAMPS recorded both stamp with the packets' clock:
    then msg_source and the reader's keys are the only difference."""
    live = _flat(yaml.safe_load(r.render(r.parse({**LIVE, "TIME_MODE": "sensor"}), VENDOR)))
    rec = _flat(yaml.safe_load(r.render(r.parse(env(TIME_MODE="sensor", RECORDING_STAMPS="recorded")),
                                        VENDOR)))
    assert {k.rsplit(".", 1)[-1] for k in live if live[k] != rec[k]} == {"msg_source", "pcap_path"}


def test_recording_only_keys_are_in_the_vendor_file_once():
    for key in r.RECORDING_ONLY_KEYS:
        assert len(r._key_re(key).findall(VENDOR)) == 1, key


# ---------------------------------------------------------------- the capture check: accepted


@pytest.mark.parametrize("name,container,order,stamps", [
    ("helios.pcap", "pcap", "little-endian", "microsecond"),
    ("helios-ns-be.pcap", "pcap", "big-endian", "nanosecond"),
    ("helios.pcapng", "pcapng", "little-endian", "per interface (pcapng)"),
])
def test_accepted_captures(recordings, name, container, order, stamps):
    problems, facts = inspected(name)
    assert problems == []
    assert (facts["container"], facts["byte_order"], facts["timestamps"]) == (container, order, stamps)
    assert facts["linktype"] == "1 (Ethernet)" and facts["records"] == 13
    assert (facts["udp_packets_to_data_port"], facts["msop_packets"]) == (12, 12)
    assert (facts["udp_packets_to_device_port"], facts["difop_packets"]) == (1, 1)
    assert facts["scanned_whole_file"] is True and facts["cut_short_at"] is None
    assert facts["bytes"] == (recordings / name).stat().st_size


@pytest.mark.parametrize("kw", [
    {"order": "<", "nanosecond": True}, {"order": ">", "nanosecond": False},
], ids=["little-endian nanosecond", "big-endian microsecond"])
def test_the_other_classic_magics_are_accepted(own, kw):
    assert inspected(write(own, "x.pcap", cap.frames_of(HELIOS), **kw))[0] == []


def test_big_endian_pcapng_is_accepted(own):
    problems, facts = inspected(write(own, "be.pcapng", cap.frames_of(HELIOS), order=">"))
    assert problems == [] and facts["byte_order"] == "big-endian" and facts["msop_packets"] == 12


def test_pcapng_simple_and_obsolete_packet_blocks_are_read(own):
    frames = cap.frames_of(HELIOS)
    out = bytearray(cap._pcapng_block("<", 0x0A0D0D0A, struct.pack("<IHHq", 0x1A2B3C4D, 1, 0, -1)))
    out += cap._pcapng_block("<", 1, struct.pack("<HHI", 1, 0, 262144))
    for index, (_, frame) in enumerate(frames):
        if index % 2:
            out += cap._pcapng_block("<", 3, struct.pack("<I", len(frame)) + frame)
        else:
            out += cap._pcapng_block("<", 2, struct.pack("<HHIIII", 0, 0, 0, 0, len(frame), len(frame)) + frame)
    out += cap._pcapng_block("<", 5, b"\x00" * 12)  # an interface statistics block: skipped
    (own / "blocks.pcapng").write_bytes(bytes(out))
    problems, facts = inspected("blocks.pcapng")
    assert problems == [] and facts["msop_packets"] == 12 and facts["difop_packets"] == 1


def test_other_ports_and_models(recordings):
    assert inspected("helios-6700.pcap", data=6700, device=7789)[0] == []
    problems, facts = inspected("m1-nodifop.pcap", model="rsm1")
    assert problems == [] and facts["difop_packets"] == 0  # M1 decodes without DIFOP


def test_other_traffic_beside_the_sensor_is_accepted(own):
    other = [(cap.T0 + 0.001 * i, cap.udp_frame(b"\x00" * 44, 319, src="192.168.1.9")) for i in range(40)]
    arp = [(cap.T0, cap.HOST_MAC + cap.SENSOR_MAC + b"\x08\x06" + bytes(28))]
    name = write(own, "mixed.pcap", sorted(cap.frames_of(HELIOS) + other + arp, key=lambda x: x[0]))
    problems, facts = inspected(name)
    assert problems == []
    assert list(facts["udp_destination_ports"].items())[0] == ("319", 40)  # most common first


def test_a_last_record_cut_short_is_accepted_and_noted(own):
    """libpcap stops at a record cut short; rs_driver takes any stop for the end of the file, so it
    loops or ends there (a capture killed mid-write plays up to its last whole record)."""
    name = write(own, "cut.pcap", cap.frames_of(HELIOS), cut_last=100)
    problems, facts = inspected(name)
    assert problems == []
    assert facts["records"] == 12 and facts["cut_short_at"] == (own / name).stat().st_size - (16 + 1290 - 100)


def test_airylite_packets_are_told_apart_by_byte_5():
    assert r.packet_kind(b"\x55\xaa\x05\x5a") == "msop"
    assert r.packet_kind(b"\xa5\xff\x00\x5a\x11\x11\x55\x55") == "difop"
    assert r.packet_kind(b"\xaa\x55\x00") == "imu"
    assert r.packet_kind(b"\x5a\xff\x00\x00\x00\x01") == "msop"
    assert r.packet_kind(b"\x5a\xff\x00\x00\x00\x03") == "difop"
    assert r.packet_kind(b"\x5a\xff\x00\x00\x00\x02") == "imu"
    assert r.packet_kind(b"\x5a\xff\x00\x00\x00\x07") is None
    assert r.packet_kind(b"\x5a\xff") is None and r.packet_kind(b"") is None
    assert r.packet_kind(b"\xee\xff\x06\x01") is None  # another vendor's packet


def test_packet_kinds_are_the_drivers():
    """The same first bytes LidarDriverImpl::internalProcessPacket dispatches on."""
    text = (REPO / "src/rs_driver/src/rs_driver/driver/lidar_driver_impl.hpp").read_text()
    for line in ("MSOP_HEADER_ID[2] = { 0x55, 0xAA };", "DIFOP_HEADER_ID[2] = { 0xA5, 0xFF };",
                 "IMU_HEADER_ID[2] = { 0xAA, 0x55 };", "AIRYLITE_HEADER_ID[2] = { 0x5A, 0xFF };"):
        assert line in text


def test_the_reader_is_what_the_check_assumes():
    """The facts of rs_driver's pcap reader the check is built on (input_pcap.hpp, input.hpp),
    pinned as text: a vendor update that changes one fails here."""
    reader = (REPO / "src/rs_driver/src/rs_driver/driver/input/input_pcap.hpp").read_text()
    base = (REPO / "src/rs_driver/src/rs_driver/driver/input/input.hpp").read_text()
    assert "pcap_ = pcap_open_offline(input_param_.pcap_path.c_str(), errbuf);" in reader  # libpcap
    assert "#define ETH_HDR_LEN   42" in base and ", pcap_offset_(ETH_HDR_LEN)" in reader
    assert 'msop_stream << "udp dst port " << input_param_.msop_port;' in reader
    assert 'difop_stream << "udp dst port " << input_param_.difop_port;' in reader
    assert "int dataLen = (int)(header->len - pcap_offset_ - pcap_tail_);" in reader  # not caplen
    assert "memcpy(pkt->data(), pkt_data + pcap_offset_, dataLen);" in reader
    # Pacing: a fixed delay per frame, 100 ms / pcap_rate; the records' timestamps are never read.
    assert "millisec_to_delay_ = (uint64_t)(DELAY_CALC_BASE / play_rate_);" in reader
    assert "static constexpr float DELAY_CALC_BASE = 100.0f;" in reader
    assert "static constexpr float MAX_PLAY_RATE = 10.0f;" in reader
    assert "header->ts" not in reader
    # The end of the file: repeat reopens it, otherwise the reader thread ends (the node stays up).
    assert "cb_excep_(Error(ERRCODE_PCAPREPEAT));" in reader and "cb_excep_(Error(ERRCODE_PCAPEXIT));" in reader


# ---------------------------------------------------------------- the capture check: refused


def test_missing_file(recordings):
    assert one(inspected("nothing.pcap")[0]) == (
        f"RECORDING_FILE='{REC}nothing.pcap' does not exist; accepted: a capture file mounted at "
        f"{REC} (for example a read-only bind mount of the host's recordings directory)")


def test_a_directory_is_refused(own):
    (own / "dir.pcap").mkdir()
    assert one(inspected("dir.pcap")[0]).endswith("is not a regular file; accepted: a capture file")


def test_unreadable_file(own):
    if os.getuid() == 0:
        pytest.skip("root reads anything")
    (own / "helios.pcap").chmod(0)
    problem = one(inspected("helios.pcap")[0])
    assert "cannot be read (Permission denied) as uid" in problem and "mode 0644" in problem


def test_a_link_out_of_the_directory_is_refused(own, tmp_path):
    outside = tmp_path / "outside.pcap"
    outside.write_bytes((own / "helios.pcap").read_bytes())
    (own / "out.pcap").symlink_to(outside)
    (own / "in.pcap").symlink_to(own / "helios.pcap")
    assert one(inspected("out.pcap")[0]).endswith(f"is a link out of {REC}; accepted: a file inside it")
    assert inspected("in.pcap")[0] == []


@pytest.mark.parametrize("data,starts", [
    (b"", "empty"), (b"this is not a capture", "74 68 69 73"), (b"\x1f\x8b\x08\x00rest", "1f 8b 08 00"),
    (b"\xd4\xc3", "d4 c3"),
])
def test_not_a_capture(own, data, starts):
    (own / "x.pcap").write_bytes(data)
    problem = one(inspected("x.pcap")[0])
    assert f"is not a pcap or pcapng file (it starts {starts})" in problem and "not compressed" in problem


def test_short_header(own):
    (own / "x.pcap").write_bytes(b"\xd4\xc3\xb2\xa1" + bytes(10))
    assert "is shorter than a pcap header (14 of 24 bytes)" in one(inspected("x.pcap")[0])


@pytest.mark.parametrize("magic", [b"\x34\xcd\xb2\xa1", b"\xa1\xb2\xcd\x34"])
def test_modified_pcap_is_refused_by_name(own, magic):
    (own / "x.pcap").write_bytes(magic + bytes(20))
    problem = one(inspected("x.pcap")[0])
    assert "is a modified (Kuznetzov) pcap file" in problem and "editcap -F pcap IN OUT" in problem


def test_format_must_match_the_file(recordings):
    assert one(inspected("helios.pcapng", fmt="pcap")[0]) == (
        f"RECORDING_FORMAT=pcap but RECORDING_FILE='{REC}helios.pcapng' is a pcapng file; accepted: "
        "RECORDING_FORMAT=pcapng for this file (the driver reads both; no conversion is needed)")
    assert one(inspected("helios.pcap", fmt="pcapng")[0]).startswith(
        f"RECORDING_FORMAT=pcapng but RECORDING_FILE='{REC}helios.pcap' is a pcap file")


@pytest.mark.parametrize("linktype,known", [
    (113, " (Linux cooked capture)"), (276, " (Linux cooked capture v2)"), (101, " (raw IP)"),
    (0, " (BSD loopback)"), (228, " (raw IPv4)"), (105, ""),
    (0x04000001, ""),  # Ethernet with a frame check sequence: four more bytes per record
])
def test_link_types_the_reader_misreads(own, linktype, known):
    name = write(own, "x.pcap", cap.frames_of(HELIOS), linktype=linktype)
    problem = one(inspected(name)[0])
    assert f"has link type {linktype}{known}; the driver reads every record as an untagged Ethernet frame" \
        in problem
    assert "accepted: link type 1 (Ethernet)" in problem and "tcpdump -i <interface>, not -i any" in problem


def test_cooked_capture_fixture(recordings):
    assert "has link type 113 (Linux cooked capture)" in one(inspected("helios-cooked.pcap")[0])


def test_pcapng_with_a_second_link_type_is_refused(recordings, own):
    assert "has link type 113" in one(inspected("helios-two-links.pcapng")[0])
    # ... also when the other interface is described after the scanned part
    frames = cap.frames_of(cap.helios_packets(2))
    cap.write_pcapng(own / "late.pcapng", frames)
    with open(own / "late.pcapng", "ab") as handle:
        handle.write(cap._pcapng_block("<", 1, struct.pack("<HHI", 113, 0, 262144)))
    assert "has link type 113" in one(inspected("late.pcapng", limit=64 * 1024)[0])


def test_pcapng_without_an_interface_or_byte_order(own):
    shb = cap._pcapng_block("<", 0x0A0D0D0A, struct.pack("<IHHq", 0x1A2B3C4D, 1, 0, -1))
    frame = cap.frames_of(HELIOS)[0][1]
    packet = cap._pcapng_block("<", 6, struct.pack("<IIIII", 0, 0, 0, len(frame), len(frame)) + frame)
    (own / "a.pcapng").write_bytes(shb + packet)
    assert "has a pcapng packet for an interface the file does not describe" in one(inspected("a.pcapng")[0])
    (own / "b.pcapng").write_bytes(shb)
    assert "describes no capture interface" in one(inspected("b.pcapng")[0])
    (own / "c.pcapng").write_bytes(cap._pcapng_block("<", 0x0A0D0D0A, bytes(16)))
    assert "section header without the byte-order magic" in one(inspected("c.pcapng")[0])
    idb = cap._pcapng_block("<", 1, struct.pack("<HHI", 1, 0, 262144))
    other = cap._pcapng_block(">", 0x0A0D0D0A, struct.pack(">IHHq", 0x1A2B3C4D, 1, 0, -1))
    (own / "d.pcapng").write_bytes(shb + idb + packet + other)
    assert "sections of different byte orders" in one(inspected("d.pcapng")[0])


def test_no_packet_to_the_data_port_names_the_ports(own):
    other = [(cap.T0 + 0.001 * i, cap.udp_frame(b"\x00" * 44, 319)) for i in range(40)]
    name = write(own, "x.pcap", sorted(cap.frames_of(HELIOS) + other, key=lambda x: x[0]))
    problem = one(inspected(name, data=6700, device=7788)[0])
    assert problem == (
        f"RECORDING_FILE='{REC}x.pcap' has no UDP packet to DATA_PORT 6700 (53 packets read); the UDP "
        "destination ports it holds: 319 (40 packets), 6699 (12 packets), 7788 (1 packets). Accepted: "
        "set DATA_PORT to the port the sensor sent its data to (RoboSense MSOP packets go to port "
        "6699: set DATA_PORT=6699)")


def test_no_udp_at_all(own):
    arp = [(cap.T0, cap.HOST_MAC + cap.SENSOR_MAC + b"\x08\x06" + bytes(28))]
    problem = one(inspected(write(own, "x.pcap", arp))[0])
    assert "has no UDP packet to DATA_PORT 6699 (1 packets read); it holds no UDP packets the driver reads" \
        in problem
    assert one(inspected(write(own, "empty.pcap", []))[0]).startswith(
        f"RECORDING_FILE='{REC}empty.pcap' has no UDP packet to DATA_PORT 6699 (0 packets read)")


def test_packets_to_the_data_port_that_are_not_msop(own):
    other = [(cap.T0 + 0.001 * i, cap.udp_frame(b"\xee\xff\x06\x01" + bytes(1076), 6699)) for i in range(9)]
    name = write(own, "x.pcap", other + cap.frames_of(HELIOS, 6700, 7788))
    problem = inspected(name)[0][0]
    assert "has 9 UDP packets to DATA_PORT 6699, none of them a RoboSense MSOP packet" in problem
    assert problem.endswith("RoboSense MSOP packets go to port 6700: set DATA_PORT=6700")


def test_no_difop_for_a_model_that_needs_it(recordings):
    problem = one(inspected("helios-nodifop.pcap")[0])
    assert "has MSOP packets to DATA_PORT 6699 but no DIFOP packet (starting a5 ff) to DEVICE_PORT 7788 " \
           "or any other port" in problem
    assert "RS-Helios takes its calibration angles from the sensor's DIFOP packets" in problem
    assert "tcpdump -s 0 -i <interface> -w OUT.pcap 'udp and (dst port 6699 or dst port 7788)'" in problem
    assert one(inspected("helios-difop-7789.pcap")[0]) == (
        f"RECORDING_FILE='{REC}helios-difop-7789.pcap' has no DIFOP packet to DEVICE_PORT 7788; its "
        "DIFOP packets (starting a5 ff) go to port 7789. Accepted: set DEVICE_PORT=7789")
    assert inspected("helios-difop-7789.pcap", device=7789)[0] == []


@pytest.mark.parametrize("model", [m.key for m in r.MODELS_LIST if m.lidar_type != "RSM1_JUMBO"])
def test_difop_is_required_exactly_where_the_decoder_needs_it(recordings, model):
    """The packets are RS-Helios's; the check goes by the first bytes only, like the driver's
    dispatch (the decoder itself judges the rest when the node starts)."""
    device = r.MODELS[model].difop_port
    problems, _ = inspected("helios-nodifop.pcap", model=model, device=device)
    assert bool(problems) == r.MODELS[model].needs_difop


def test_vlan_tagged_capture_is_refused(recordings):
    problem = one(inspected("helios-vlan.pcap")[0])
    assert "its 12 UDP packets to DATA_PORT 6699 are VLAN-tagged (802.1Q)" in problem
    assert "tcprewrite --enet-vlan=del -i IN -o OUT" in problem


def test_packets_cut_by_the_snap_length_are_refused(recordings):
    problem = one(inspected("helios-snap.pcap")[0])
    assert "13 packets to DATA_PORT 6699 or DEVICE_PORT 7788 were captured cut short" in problem
    assert "Record with tcpdump -s 0" in problem


@pytest.mark.parametrize("wrap,why", [
    ({"ipv6": True}, "IPv6 (the reader assumes a 20-byte IPv4 header)"),
    ({"ip_options": b"\x01\x01\x01\x01"}, "IPv4 options (a 24-byte header; the reader assumes 20)"),
    ({"more_fragments": True}, "IP fragments (the reader does not reassemble them)"),
])
def test_frames_the_reader_reads_at_the_wrong_offset(own, wrap, why):
    problem = one(inspected(write(own, "x.pcap", cap.frames_of(HELIOS, **wrap)))[0])
    assert f"13 packets to DATA_PORT 6699 or DEVICE_PORT 7788 use {why}" in problem
    assert "accepted: untagged Ethernet, IPv4 without options, unfragmented UDP" in problem


def test_two_sensors_in_one_file_are_refused(recordings):
    problem = one(inspected("helios-two-sensors.pcap")[0])
    assert "holds MSOP packets to DATA_PORT 6699 from 2 senders: 192.168.1.200 (12 packets), " \
           "192.168.1.201 (12 packets)" in problem
    assert "tcpdump -r IN -w OUT 'src host <the sensor>'" in problem


def test_several_problems_are_each_one_line(own):
    frames = cap.frames_of(cap.helios_packets(12 / 150, difop=False), ip_options=b"\x01\x01\x01\x01")
    problems, _ = inspected(write(own, "x.pcap", frames, snaplen=200))
    assert len(problems) == 3 and all("\n" not in p and p.startswith("RECORDING_FILE=") for p in problems)


def test_the_scan_is_bounded(own):
    """Past the limit only the record headers are read: a wrong port is reported for the scanned
    part, and the records are still counted to the end."""
    frames = cap.frames_of(cap.helios_packets(4))  # 600 MSOP, about 780 kB
    name = write(own, "long.pcap", frames)
    problems, facts = inspected(name, limit=128 * 1024)
    assert problems == []
    assert facts["scanned_whole_file"] is False and 90 < facts["scanned_packets"] < 110
    assert facts["records"] == len(frames)
    late = cap.frames_of(cap.helios_packets(1), 6800, 7800) + cap.frames_of(cap.helios_packets(1))
    problem = one(inspected(write(own, "late.pcap", late), limit=128 * 1024)[0])
    assert "has no UDP packet to DATA_PORT 6699 in its first 0 MiB" in problem and "6800" in problem
    assert r.SCAN_BYTES == 64 * 1024 * 1024


# ---------------------------------------------------------------- run, check and the state file


@pytest.fixture
def no_exec(monkeypatch):
    calls = []
    monkeypatch.setattr(r.os, "execve", lambda path, argv, env: calls.append((path, argv, env)))
    return calls


def run_env(tmp_path, **kw):
    return env(RSLIDAR_RUN_DIR=str(tmp_path / "run"), ROS_LOG_DIR=str(tmp_path / "log"), **kw)


def test_run_starts_the_node_on_a_good_file(recordings, no_exec, tmp_path, capsys):
    r.main(["run"], run_env(tmp_path, SENSOR_ID="east"))
    (path, argv, child), = no_exec
    assert path == r.DRIVER_NODE and argv[-2:] == ["-p", "metrolla_recording:=true"]
    assert r.STARTED_AT_ENV not in child
    assert capsys.readouterr().err.splitlines()[0] == (
        f"rslidar-driver: RoboSense RS-Helios recording {REC}helios.pcap (pcap, loop, stamps now), data "
        f"port 6699, device port 7788, topic /east/rslidar_points, frame rslidar, config "
        f"{tmp_path}/run/config.yaml, no sensor contacted")
    doc = yaml.safe_load((tmp_path / "run" / "config.yaml").read_text())
    assert doc["common"]["msg_source"] == 3


@pytest.mark.parametrize("name,fmt", [
    ("nothing.pcap", "pcap"), ("notes.pcap", "pcap"), ("helios-cooked.pcap", "pcap"),
    ("helios-nodifop.pcap", "pcap"), ("helios-vlan.pcap", "pcap"), ("helios-snap.pcap", "pcap"),
    ("helios.pcapng", "pcap"), ("helios-two-links.pcapng", "pcapng"), ("helios-two-sensors.pcap", "pcap"),
    ("helios-ipv6.pcap", "pcap"), ("helios-difop-7789.pcap", "pcap"),
])
def test_the_driver_never_starts_on_a_file_it_cannot_read(recordings, no_exec, tmp_path, capsys, name, fmt):
    code = r.main(["run"], run_env(tmp_path, RECORDING_FILE=REC + name, RECORDING_FORMAT=fmt,
                                   RECORDING_STATE_FILE=STATE + "east.json"))
    assert code == 1 and no_exec == []
    err = capsys.readouterr().err.splitlines()
    assert len(err) == 1 and err[0].startswith("rslidar-driver: refusing to start: RECORDING_F")
    assert not (tmp_path / "run").exists()  # nothing rendered
    assert os.listdir(r.STATE_FS_ROOT) == []  # no state written for a play that never started


def test_run_writes_the_first_state_and_tells_the_node(recordings, no_exec, tmp_path):
    r.main(["run"], run_env(tmp_path, RECORDING_STATE_FILE=STATE + "east.json"))
    (_, argv, child), = no_exec
    assert argv[-4:] == ["-p", "metrolla_recording:=true", "-p", f"recording_state_file:={STATE}east.json"]
    with open(os.path.join(r.STATE_FS_ROOT, "east.json")) as handle:
        state = json.load(handle)
    assert state == {"state": "playing", "loops_done": 0, "started_at": child[r.STARTED_AT_ENV]}
    assert re.fullmatch(r"\d{4}-\d\d-\d\dT\d\d:\d\d:\d\dZ", state["started_at"])
    assert os.listdir(r.STATE_FS_ROOT) == ["east.json"]  # no temporary file left
    assert oct(os.stat(os.path.join(r.STATE_FS_ROOT, "east.json")).st_mode & 0o777) == "0o644"


def test_run_refuses_when_the_state_file_cannot_be_written(recordings, no_exec, tmp_path, capsys, monkeypatch):
    monkeypatch.setattr(r, "STATE_FS_ROOT", str(tmp_path / "not-mounted") + "/")
    code = r.main(["run"], run_env(tmp_path, RECORDING_STATE_FILE=STATE + "east.json"))
    assert code == 1 and no_exec == []
    err = capsys.readouterr().err.splitlines()
    assert len(err) == 1
    assert err[0].startswith(f"rslidar-driver: refusing to start: RECORDING_STATE_FILE='{STATE}east.json' "
                             "cannot be written (No such file or directory) as uid")
    assert f"a writable directory mounted at {STATE}" in err[0]


def test_run_refuses_a_read_only_state_directory(recordings, no_exec, tmp_path, capsys):
    if os.getuid() == 0:
        pytest.skip("root writes anywhere")
    os.chmod(r.STATE_FS_ROOT, 0o555)
    try:
        code = r.main(["run"], run_env(tmp_path, RECORDING_STATE_FILE=STATE + "east.json"))
    finally:
        os.chmod(r.STATE_FS_ROOT, 0o755)
    assert code == 1 and no_exec == []
    assert "cannot be written (Permission denied)" in capsys.readouterr().err


def test_state_writes_replace_the_file_atomically(recordings):
    r.write_state(STATE + "a.json", {"state": "playing", "loops_done": 0, "started_at": "x"})
    r.write_state(STATE + "a.json", {"state": "playing", "loops_done": 1, "started_at": "x"})
    assert os.listdir(r.STATE_FS_ROOT) == ["a.json"]
    with open(os.path.join(r.STATE_FS_ROOT, "a.json")) as handle:
        assert json.load(handle)["loops_done"] == 1
    assert r.rfc3339(0) == "1970-01-01T00:00:00Z" and r.rfc3339(1700000000.9) == "2023-11-14T22:13:20Z"


def test_check_refuses_like_run(recordings):
    code, out, err = run(["check"], env(RECORDING_FILE=REC + "helios-cooked.pcap"))
    assert code == 1 and out == "" and err.count("\n") == 1 and "link type 113" in err
    code, out, err = run(["check", "--json"], env(RECORDING_FILE=REC + "nothing.pcap"))
    assert code == 1 and json.loads(out)["refused"][0].startswith("RECORDING_FILE=")


def test_selfcheck_renders_recording_mode_for_every_model(capsys):
    assert r.cmd_selfcheck({}) == 0
    assert "selfcheck ok: 21 models" in capsys.readouterr().out


# ---------------------------------------------------------------- the image


def test_image_label_names_the_formats():
    dockerfile = (REPO / "Dockerfile").read_text()
    assert f'LABEL com.metrolla.driver.recording="{",".join(r.RECORDING_FORMATS)}"' in dockerfile
    assert "libpcap-dev" in dockerfile  # rs_driver's reader is built in (DISABLE_PCAP_PARSE off)
