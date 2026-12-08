#!/usr/bin/env python3
"""Environment contract of the Metrolla RoboSense driver image (docs/METROLLA_DRIVER_CONTRACT.md).

Reads the container's environment, refuses to start on any value it does not understand, renders
the driver's config.yaml from the vendor's own config/config.yaml (only the keys the contract sets
are replaced; each must be in the vendor file exactly once) and (subcommand ``run``) execs
``rslidar_sdk_node`` with it, so signals reach the driver itself.

Standard library only: it runs in the image before the driver and in the unit and regression tests
outside the image, where there is no ROS.

With RECORDING_FILE the driver reads a pcap or pcapng capture instead of a sensor (docs, "Recording
playback"): the file is checked here, before the driver starts, for everything rs_driver's reader
would misread.

Subcommands:
  run              validate, write the config file, exec the driver (the image's default)
  check [--json]   validate and print what ``run`` would write and exec; nothing is started
  selfcheck        render every model against the vendor file (run at image build)

Exit codes: 0 ok; 1 refused (a value this image does not understand, nowhere to write, or an
unknown command).
"""

from __future__ import annotations

import difflib
import ipaddress
import json
import os
import re
import stat
import struct
import sys
import tempfile
import time
from collections import Counter
from dataclasses import dataclass, field
from typing import Mapping

PROG = "rslidar-driver"
EXIT_OK = 0
EXIT_REFUSED = 1

WORKSPACE = "/ros2_ws"
DRIVER_NODE = WORKSPACE + "/install/rslidar_sdk/lib/rslidar_sdk/rslidar_sdk_node"
# The file the legacy image reads (the node's compiled-in PROJECT_PATH + /config/config.yaml).
VENDOR_CONFIG = WORKSPACE + "/src/rslidar_sdk/config/config.yaml"
DEFAULT_RUN_DIR = "/tmp/rslidar"
DEFAULT_ROS_HOME = "/tmp/ros"

DEFAULT_DATA_PORT = 6699  # vendor default msop_port (config/config.yaml, rs_driver RSInputParam)
DEFAULT_DEVICE_PORT = 7788  # vendor default difop_port
MIN_PORT = 1024  # the driver runs as a non-root uid with no capability: no port below 1024
MAX_PORT = 65535
DEFAULT_FRAME_ID = "rslidar"  # vendor default ros_frame_id
DEFAULT_TOPIC = "rslidar_points"  # vendor default /rslidar_points, relative so it follows SENSOR_ID

# Recording playback (RECORDING_FILE). The product mounts recordings read-only at this directory.
RECORDINGS_DIR = "/var/lib/metrolla/recordings/"
# Where RECORDINGS_DIR is on this machine's file system: the same path in the image; the tests point
# it at a fixture directory.
RECORDINGS_FS_ROOT = RECORDINGS_DIR
RECORDING_FORMATS = ("pcap", "pcapng")  # rs_driver opens the file with libpcap, which reads both
RECORDING_STAMPS = ("now", "recorded")
MAX_RECORDING_PATH = 255
# RECORDING_STATE_FILE: where the playback state is written. The product mounts a writable directory
# here (the root file system is read-only); the tests point STATE_FS_ROOT at a temporary one.
STATE_DIR = "/run/metrolla/recording-state/"
STATE_FS_ROOT = STATE_DIR
# The node is told the start time of the play through its environment (the first state file is
# written here, before the node starts, and the node keeps that start time).
STARTED_AT_ENV = "METROLLA_RECORDING_STARTED_AT"

TRUE_WORDS = ("1", "true", "yes", "on")
FALSE_WORDS = ("0", "false", "no", "off")
TIME_MODES = ("host", "sensor", "gps", "ptp")


# --------------------------------------------------------------------------------------------
# Models: every lidar_type rs_driver 1.5.20 accepts (driver_param.hpp, strToLidarType), with the
# vendor's product name (rs_driver README.md, "Supported LiDARs").
# --------------------------------------------------------------------------------------------


@dataclass(frozen=True)
class Model:
    lidar_type: str  # the driver's lidar_type
    label: str  # the vendor's product name
    kind: str  # mechanical or solid-state (MEMS/flash), for messages
    difop_port: int = DEFAULT_DEVICE_PORT  # vendor default device (DIFOP) port
    max_distance: float = 200.0  # the vendor config's max_distance for this model

    @property
    def key(self) -> str:
        return self.lidar_type.lower().replace("_", "-")

    @property
    def needs_difop(self) -> bool:
        """The decoder takes its angles from the sensor's DIFOP packets and makes no cloud before
        one arrives (wait_for_difop): every mechanical model (rs_driver DecoderMech reads the
        vertical and horizontal calibration from DIFOP) and RSEMX (pitch angles from DIFOP2). The
        other solid-state decoders start with their angles ready (angles_ready_ = true)."""
        return self.kind == "mechanical" or self.lidar_type == "RSEMX"


MODELS_LIST = (
    Model("RS16", "RS-LiDAR-16", "mechanical"),
    Model("RS32", "RS-LiDAR-32", "mechanical"),
    Model("RSBP", "RS-Bpearl", "mechanical"),
    Model("RSHELIOS", "RS-Helios", "mechanical"),
    Model("RSHELIOS_16P", "RS-Helios-16P", "mechanical"),
    Model("RS128", "RS-Ruby-128", "mechanical"),
    Model("RS80", "RS-Ruby-80", "mechanical"),
    Model("RS48", "RS-Ruby-48", "mechanical"),
    Model("RSP128", "RS-Ruby-Plus-128", "mechanical"),
    Model("RSP80", "RS-Ruby-Plus-80", "mechanical"),
    Model("RSP48", "RS-Ruby-Plus-48", "mechanical"),
    Model("RSAIRY", "RS-LiDAR-AIRY", "mechanical"),
    Model("RSAIRYLITE_ETH", "RS-LiDAR-AIRYLITE-ETH", "mechanical"),
    Model("RSFAIRY", "RS-LiDAR-FAIRY", "mechanical"),
    Model("RSM1", "RS-LiDAR-M1", "solid-state"),
    Model("RSM1_JUMBO", "RS-LiDAR-M1 (jumbo packets)", "solid-state"),
    Model("RSM2", "RS-LiDAR-M2", "solid-state"),
    Model("RSM3", "RS-LiDAR-M3", "solid-state"),
    Model("RSE1", "RS-LiDAR-E1", "solid-state"),
    Model("RSMX", "RS-LiDAR-MX", "solid-state"),
    # config/config.yaml: "For RSEMX, use the port num of DIFOP2 ... Default 7766", "300 for RSEMX".
    Model("RSEMX", "RS-LiDAR-EMX", "solid-state", difop_port=7766, max_distance=300.0),
)
MODELS = {m.key: m for m in MODELS_LIST}


def normalise_model(value: str) -> str | None:
    """LIDAR_MODEL to a model key: any case, '_' or '-', optional 'robosense-' prefix; the
    driver's 'rs' may be written 'rs-' or 'rslidar-' (rs-helios, rslidar-m1) or left out where a
    letter follows it (helios, m1, bp, airy)."""
    key = value.lower().replace("_", "-")
    if key.startswith("robosense-"):
        key = key[len("robosense-"):]
    if key.startswith("rs-"):  # the vendor's product names are written RS-Helios, RS-LiDAR-M1
        key = "rs" + key[len("rs-"):]
    if key.startswith("rslidar-"):
        key = "rs" + key[len("rslidar-"):]
    if key in MODELS:
        return key
    if re.fullmatch(r"[a-z].*", key) and "rs" + key in MODELS:
        return "rs" + key
    return None


def model_list() -> str:
    return ", ".join(m.key for m in MODELS_LIST)


# --------------------------------------------------------------------------------------------
# Environment variables.
# --------------------------------------------------------------------------------------------

REQUIRED = ("LIDAR_MODEL", "SENSOR_IP")  # SENSOR_IP is optional with RECORDING_FILE
OPTIONAL = ("SENSOR_ID", "DATA_PORT", "DEVICE_PORT", "HOST_IP", "FRAME_ID", "POINTCLOUD_TOPIC",
            "TIME_MODE", "PUBLISH_SCAN", "RSLIDAR_RUN_DIR", "RECORDING_FILE", "RECORDING_FORMAT",
            "RECORDING_LOOP", "RECORDING_STAMPS", "RECORDING_STATE_FILE")
# DUAL_LIDAR: read only to refuse a dual-lidar request; one container per sensor.
# RECORDING_METADATA: the other drivers' side file; this driver has none, so it is refused by name.
COMPAT = ("DUAL_LIDAR", "RECORDING_METADATA")
KNOWN = REQUIRED + OPTIONAL + COMPAT
# Names the vendor, the legacy fleets' .env files or other drivers use for the same thing.
ALIASES = {
    "LIDAR_TYPE": "LIDAR_MODEL", "SENSOR_TYPE": "LIDAR_MODEL", "SENSOR_MODEL": "LIDAR_MODEL",
    "LIDAR_IP": "SENSOR_IP", "DEVICE_IP": "SENSOR_IP",
    "MSOP_PORT": "DATA_PORT", "SENSOR_PORT": "DATA_PORT", "LIDAR_PORT": "DATA_PORT",
    "DIFOP_PORT": "DEVICE_PORT", "HOST_ADDRESS": "HOST_IP", "ROS_FRAME_ID": "FRAME_ID",
    "ROS_SEND_POINT_CLOUD_TOPIC": "POINTCLOUD_TOPIC", "USE_LIDAR_CLOCK": "TIME_MODE",
    "TIMESTAMP_MODE": "TIME_MODE", "CONFIG_PATH": "RSLIDAR_RUN_DIR",
    "RECORDING_PATH": "RECORDING_FILE", "RECORDING_PCAP": "RECORDING_FILE",
    "RECORDING_REPEAT": "RECORDING_LOOP", "RECORDING_TIMESTAMPS": "RECORDING_STAMPS",
    "RECORDING_STATE": "RECORDING_STATE_FILE",
}
# Any other variable that starts with one of these is refused as a probable typo. METROLLA_ is not
# among them: the stack may pass its own METROLLA_* variables to every service.
STRICT_PREFIXES = ("RSLIDAR_", "LIDAR_", "SENSOR_", "DATA_", "DEVICE_", "HOST_", "TIME_", "FRAME_",
                   "POINTCLOUD_", "PUBLISH_", "MSOP_", "DIFOP_", "USE_LIDAR", "TIMESTAMP_",
                   "ROS_FRAME", "ROS_SEND", "CONFIG_PATH", "RECORDING_")

ACCEPTED = {
    "LIDAR_MODEL": "a RoboSense model such as rshelios, rs128 or rsm1 (the full list is in the "
                   "message when the name is unknown)",
    "SENSOR_IP": "the sensor's own IPv4 address, for example 192.168.1.200",
    "SENSOR_ID": "a lowercase letter then up to 30 lowercase letters, digits or single '_'",
    "DATA_PORT": f"a UDP port {MIN_PORT}-{MAX_PORT} (default {DEFAULT_DATA_PORT})",
    "DEVICE_PORT": f"a UDP port {MIN_PORT}-{MAX_PORT} other than DATA_PORT (default "
                   f"{DEFAULT_DEVICE_PORT}, 7766 for rsemx)",
    "HOST_IP": "the host's IPv4 address on the sensor network, optionally with /1-/32",
    "FRAME_ID": f"letters, digits and '_', not starting with a digit (default {DEFAULT_FRAME_ID})",
    "POINTCLOUD_TOPIC": f"a ROS topic name (default {DEFAULT_TOPIC})",
    "TIME_MODE": "host, sensor, gps or ptp (default host)",
    "PUBLISH_SCAN": "a false value (0, false, no, off): this driver has no laser scan output",
    "RSLIDAR_RUN_DIR": f"an absolute directory path (default {DEFAULT_RUN_DIR})",
    "RECORDING_FILE": f"the absolute path of a pcap or pcapng capture under {RECORDINGS_DIR}",
    "RECORDING_FORMAT": "pcap or pcapng (with RECORDING_FILE)",
    "RECORDING_LOOP": "1 (loop, the default) or 0 (play once), with RECORDING_FILE",
    "RECORDING_STAMPS": "now (host time, the default) or recorded (the packets' own time), with "
                        "RECORDING_FILE",
    "RECORDING_STATE_FILE": f"the absolute path of a .json file directly under {STATE_DIR}, with "
                            "RECORDING_FILE",
}

_PORT_RE = re.compile(r"[1-9][0-9]{0,4}")
_OCTET = r"(?:25[0-5]|2[0-4][0-9]|1[0-9][0-9]|[1-9]?[0-9])"
_IPV4_RE = re.compile(rf"{_OCTET}\.{_OCTET}\.{_OCTET}\.{_OCTET}")
_PREFIX_RE = re.compile(r"[1-9]|[12][0-9]|3[0-2]")
_SENSOR_ID_RE = re.compile(r"[a-z][a-z0-9_]{0,30}")  # metrolla-edge deployment schema, sensors[].id
_FRAME_RE = re.compile(r"[A-Za-z_][A-Za-z0-9_]{0,63}")
_TOPIC_RE = re.compile(r"/?[A-Za-z][A-Za-z0-9_]*(?:/[A-Za-z][A-Za-z0-9_]*)*")
_RECORDING_RE = re.compile(re.escape(RECORDINGS_DIR) + r"[A-Za-z0-9_.-]+(?:/[A-Za-z0-9_.-]+)*")
_STATE_RE = re.compile(re.escape(STATE_DIR) + r"[A-Za-z0-9_][A-Za-z0-9_.-]{0,122}\.json")


@dataclass
class Recording:
    """RECORDING_FILE and its companions: the driver reads this capture instead of a sensor."""
    file: str
    format: str  # pcap or pcapng (RECORDING_FORMAT; the file's magic must match)
    loop: bool
    stamps: str  # now: host time; recorded: the packets' own time
    state_file: str | None = None  # RECORDING_STATE_FILE: where the playback state is written
    facts: dict = field(default_factory=dict)  # what inspect_recording found


@dataclass
class Settings:
    model: Model
    sensor_ip: str | None  # None only with a recording: no sensor is contacted
    sensor_id: str | None
    data_port: int
    device_port: int
    host_ip: str | None
    frame_id: str
    topic: str
    time_mode: str
    run_dir: str
    sources: dict[str, str] = field(default_factory=dict)  # variable -> "env" or "default"
    recording: Recording | None = None

    @property
    def namespace(self) -> str:
        return "/" + self.sensor_id if self.sensor_id else "/"

    @property
    def resolved_topic(self) -> str:
        if self.topic.startswith("/"):
            return self.topic
        return self.namespace.rstrip("/") + "/" + self.topic

    @property
    def config_path(self) -> str:
        return self.run_dir.rstrip("/") + "/config.yaml"


class Refused(Exception):
    def __init__(self, problems: list[str]):
        super().__init__("\n".join(problems))
        self.problems = problems


def shown(value: str) -> str:
    """A value as it appears in a message: quoted, escaped, cut short."""
    text = value if len(value) <= 64 else value[:61] + "..."
    if text.isprintable() and text.isascii():
        return "'" + text + "'"
    return ascii(text)


def _ipv4(name: str, value: str, problems: list[str], what: str) -> ipaddress.IPv4Address | None:
    if not _IPV4_RE.fullmatch(value):
        problems.append(f"{name}={shown(value)} is not an IPv4 address; accepted: {what} in dotted "
                        "decimal without leading zeros, for example 192.168.1.200")
        return None
    address = ipaddress.IPv4Address(value)
    if address.is_unspecified or address.is_multicast or address.is_reserved or \
            address == ipaddress.IPv4Address("255.255.255.255"):
        problems.append(f"{name}={shown(value)} is not a unicast address; accepted: {what}, not "
                        "0.0.0.0, multicast (224-239.x.x.x), 240.x.x.x and above or broadcast")
        return None
    return address


def _port(name: str, value: str, problems: list[str], default_text: str) -> int | None:
    if not _PORT_RE.fullmatch(value) or not MIN_PORT <= int(value) <= MAX_PORT:
        problems.append(f"{name}={shown(value)} is not a usable UDP port; accepted: a whole number "
                        f"{MIN_PORT}-{MAX_PORT} without leading zeros ({default_text})")
        return None
    return int(value)


def _false_only(name: str, value: str, problems: list[str], why: str) -> None:
    word = value.lower()
    if word in FALSE_WORDS:
        return
    if word in TRUE_WORDS:
        problems.append(f"{name}={shown(value)} is not supported by this image; accepted: unset or "
                        f"a false value ({', '.join(FALSE_WORDS)}). {why}")
        return
    problems.append(f"{name}={shown(value)} is not a boolean; accepted: unset or a false value "
                    f"({', '.join(FALSE_WORDS)}, any case). {why}")


def parse(env: Mapping[str, str]) -> Settings:
    """Validate the environment. Raises Refused with one line per problem."""
    problems: list[str] = []
    sources: dict[str, str] = {}

    def get(name: str) -> str | None:
        value = env.get(name)
        if value is None:
            sources[name] = "default"
            return None
        sources[name] = "env"
        return value

    # The switch itself (ros_entrypoint.sh hands over for any value but unset, empty and 0).
    switch = env.get("METROLLA_DRIVER_CONTRACT")
    if switch is not None and switch != "1":
        problems.append(f"METROLLA_DRIVER_CONTRACT={shown(switch)} is not a contract version this "
                        "image knows; accepted: 1 (this contract), or unset, empty or 0 for the "
                        "released v1.5.18 behaviour")

    # Empty values: a template that rendered nothing must not fall back to a default silently.
    for name in REQUIRED + OPTIONAL:  # an empty DUAL_LIDAR means false, as in the Seyond image
        if name in env and env[name] == "":
            problems.append(f"{name} is set but empty; accepted: {ACCEPTED[name]}"
                            + ("" if name in REQUIRED else ", or unset it for the default"))
    present = {k: v for k, v in env.items() if k in KNOWN and v != ""}

    # LIDAR_MODEL
    model = None
    raw = present.get("LIDAR_MODEL")
    if "LIDAR_MODEL" not in env:
        problems.append("LIDAR_MODEL is not set; accepted (any case, '_' or '-', optional "
                        f"'robosense-' prefix, 'rs' optional before a letter): {model_list()}")
    elif raw is not None:
        key = normalise_model(raw)
        if key is None:
            problems.append(f"LIDAR_MODEL={shown(raw)} is not a RoboSense model this image knows; "
                            "accepted (any case, '_' or '-', optional 'robosense-' prefix, 'rs' "
                            f"optional before a letter): {model_list()}")
        else:
            model = MODELS[key]
    get("LIDAR_MODEL")

    # With RECORDING_FILE the driver reads a capture and contacts no sensor: SENSOR_IP is optional.
    recording_mode = "RECORDING_FILE" in env

    # SENSOR_IP
    sensor = None
    if "SENSOR_IP" not in env and not recording_mode:
        problems.append("SENSOR_IP is not set; accepted: the sensor's own IPv4 address, for example "
                        "192.168.1.200 (the RoboSense factory address)")
    elif "SENSOR_IP" in present:
        sensor = _ipv4("SENSOR_IP", present["SENSOR_IP"], problems, "the sensor's own IPv4 address")
    get("SENSOR_IP")

    # SENSOR_ID
    sensor_id = None
    value = get("SENSOR_ID")
    if value:
        if not _SENSOR_ID_RE.fullmatch(value) or "__" in value:
            problems.append(f"SENSOR_ID={shown(value)} is not a sensor id; accepted: 1-31 characters, "
                            "a lowercase letter then lowercase letters, digits or single '_' (it "
                            "becomes the node's ROS namespace)")
        else:
            sensor_id = value

    # DATA_PORT / DEVICE_PORT. The sensor sends MSOP (points) and DIFOP (device and calibration)
    # packets to two ports set on the sensor. The driver cannot tell senders apart, so a second
    # sensor needs its own pair: a moved DATA_PORT with the default DEVICE_PORT would share one
    # DIFOP port between two sensors (and calibrate one with the other's angles), so it is refused.
    data_port = DEFAULT_DATA_PORT
    value = get("DATA_PORT")
    data_ok = True
    if value:
        port = _port("DATA_PORT", value, problems, f"default {DEFAULT_DATA_PORT}")
        data_ok = port is not None
        data_port = port if port is not None else data_port
    device_port = None
    value = get("DEVICE_PORT")
    if value:
        device_port = _port("DEVICE_PORT", value, problems,
                            f"default {DEFAULT_DEVICE_PORT}, 7766 for rsemx; not DATA_PORT")
    elif "DEVICE_PORT" not in env and data_ok:
        if data_port != DEFAULT_DATA_PORT:
            problems.append(f"DEVICE_PORT is not set and DATA_PORT={data_port} is not the default "
                            f"{DEFAULT_DATA_PORT}; accepted: set DEVICE_PORT too, to the DIFOP port "
                            "this sensor is set to send to (each sensor on a host needs its own "
                            "DATA_PORT and DEVICE_PORT)")
        elif model is not None:
            device_port = model.difop_port
    if data_ok and device_port is not None and device_port == data_port:
        problems.append(f"DEVICE_PORT={device_port} is the same as DATA_PORT; accepted: a different "
                        "port, the sensor sends data (MSOP) and device (DIFOP) packets to two ports")

    # HOST_IP
    host_ip = None
    value = get("HOST_IP")
    if value:
        address, _, prefix = value.partition("/")
        if "/" in value and not _PREFIX_RE.fullmatch(prefix):
            problems.append(f"HOST_IP={shown(value)} has no usable prefix length; accepted: the "
                            "host's IPv4 address on the sensor network, optionally with /1-/32, for "
                            "example 192.168.1.102/24")
        else:
            host = _ipv4("HOST_IP", address, problems,
                         "the host's IPv4 address on the sensor network (optionally with /1-/32)")
            if host is not None:
                host_ip = value
                if sensor is not None and host == sensor:
                    problems.append(f"HOST_IP={shown(value)} is the sensor's own address; accepted: "
                                    "the host's address on the sensor network")
                    host_ip = None
                elif sensor is not None and prefix:
                    network = ipaddress.IPv4Interface(value).network
                    if sensor not in network:
                        problems.append(f"HOST_IP={shown(value)}: the sensor at {sensor} is not in "
                                        f"the host's subnet {network}; accepted: a host address in "
                                        "the sensor's subnet")
                        host_ip = None

    # FRAME_ID
    frame_id = DEFAULT_FRAME_ID
    value = get("FRAME_ID")
    if value:
        if not _FRAME_RE.fullmatch(value):
            problems.append(f"FRAME_ID={shown(value)} is not a frame id; accepted: 1-64 characters, "
                            "letters, digits and '_', not starting with a digit (default "
                            f"{DEFAULT_FRAME_ID})")
        else:
            frame_id = value

    # POINTCLOUD_TOPIC
    topic = DEFAULT_TOPIC
    value = get("POINTCLOUD_TOPIC")
    if value:
        if not _TOPIC_RE.fullmatch(value) or "__" in value or len(value) > 200:
            problems.append(f"POINTCLOUD_TOPIC={shown(value)} is not a ROS topic name; accepted: "
                            "'/'-separated tokens of letters, digits and single '_', each starting "
                            "with a letter, absolute (/x) or relative to the SENSOR_ID namespace "
                            f"(default {DEFAULT_TOPIC})")
        else:
            topic = value

    # TIME_MODE
    time_mode = "host"
    value = get("TIME_MODE")
    if value:
        word = value.lower()
        if word == "ntp":
            problems.append(f"TIME_MODE={shown(value)} is not supported by this image; accepted: "
                            "host (the default), or sensor, gps or ptp (stamp with the sensor's own "
                            "clock); RoboSense sensors take time from GPS (PPS and NMEA) or PTP, "
                            "set on the sensor, not from NTP")
        elif word not in TIME_MODES:
            problems.append(f"TIME_MODE={shown(value)} is not a time mode; accepted, any case: host "
                            "(stamp with the host's receive time, the default), sensor, gps or ptp "
                            "(stamp with the sensor's own clock; the sensor must be set to that "
                            "time source on its web page)")
        else:
            time_mode = word

    # PUBLISH_SCAN: the driver has no LaserScan output.
    value = get("PUBLISH_SCAN")
    if value:
        _false_only("PUBLISH_SCAN", value, problems,
                    "rslidar_sdk publishes point clouds only, no laser scan")

    # RSLIDAR_RUN_DIR
    run_dir = DEFAULT_RUN_DIR
    value = get("RSLIDAR_RUN_DIR")
    if value:
        if not value.startswith("/") or not re.fullmatch(r"/[A-Za-z0-9_./-]*", value) or \
                "/../" in value + "/":
            problems.append(f"RSLIDAR_RUN_DIR={shown(value)} is not an absolute directory path; "
                            "accepted: an absolute path of letters, digits, '_', '.', '-' and '/' "
                            f"(default {DEFAULT_RUN_DIR})")
        else:
            run_dir = value

    # DUAL_LIDAR (the Seyond image's flag)
    value = env.get("DUAL_LIDAR")
    if value:
        _false_only("DUAL_LIDAR", value, problems, "Run one container per RoboSense sensor")

    # RECORDING_FILE, RECORDING_FORMAT, RECORDING_LOOP, RECORDING_STAMPS, RECORDING_STATE_FILE:
    # recording playback. Only the values are checked here; the file itself in inspect().
    recording = None
    rec_file = get("RECORDING_FILE")
    rec_format = get("RECORDING_FORMAT")
    rec_loop = get("RECORDING_LOOP")
    rec_stamps = get("RECORDING_STAMPS")
    rec_state = get("RECORDING_STATE_FILE")
    path_ok = False
    if rec_file:
        if not _RECORDING_RE.fullmatch(rec_file) or any(part in (".", "..") for part in rec_file.split("/")):
            problems.append(f"RECORDING_FILE={shown(rec_file)} is not a path this image reads; accepted: "
                            f"an absolute path under {RECORDINGS_DIR} of letters, digits, '_', '.', "
                            f"'-' and '/', without '.' or '..' components, for example "
                            f"{RECORDINGS_DIR}east.pcap")
        elif len(rec_file) > MAX_RECORDING_PATH:
            problems.append(f"RECORDING_FILE is {len(rec_file)} characters long; accepted: at most "
                            f"{MAX_RECORDING_PATH} characters")
        else:
            path_ok = True
    for name, value in (("RECORDING_FORMAT", rec_format), ("RECORDING_LOOP", rec_loop),
                        ("RECORDING_STAMPS", rec_stamps), ("RECORDING_STATE_FILE", rec_state)):
        if value and not recording_mode:
            problems.append(f"{name}={shown(value)} is set without RECORDING_FILE; accepted: unset, "
                            "or together with RECORDING_FILE")
    fmt = None
    if recording_mode and rec_format:
        word = rec_format.lower()
        if word not in RECORDING_FORMATS:
            problems.append(f"RECORDING_FORMAT={shown(rec_format)} is not a recording format this "
                            "driver reads; accepted: pcap or pcapng (rs_driver reads the file with "
                            "libpcap). Convert anything else on the host: editcap -F pcap IN OUT")
        else:
            fmt = word
    elif recording_mode and "RECORDING_FORMAT" not in env:
        problems.append("RECORDING_FORMAT is not set; accepted with RECORDING_FILE: pcap or pcapng "
                        "(what the file is)")
    loop = True
    if recording_mode and rec_loop:
        if rec_loop not in ("0", "1"):
            problems.append(f"RECORDING_LOOP={shown(rec_loop)} is not 1 or 0; accepted: 1 (play the "
                            "file in a loop, the default) or 0 (play it once, then stay up idle)")
        else:
            loop = rec_loop == "1"
    stamps = "now"
    if recording_mode and rec_stamps:
        if rec_stamps.lower() not in RECORDING_STAMPS:
            problems.append(f"RECORDING_STAMPS={shown(rec_stamps)} is not now or recorded; accepted: now "
                            "(clouds stamped with the host clock, the default) or recorded (the "
                            "packets' own time, the sensor's clock when the capture was made)")
        else:
            stamps = rec_stamps.lower()
    if recording_mode and rec_state and not _STATE_RE.fullmatch(rec_state):
        problems.append(f"RECORDING_STATE_FILE={shown(rec_state)} is not a state file path this image "
                        f"writes; accepted: {STATE_DIR}<name>.json, the name of letters, digits, '_', "
                        f"'.' and '-' (no directories), for example {STATE_DIR}east.json")
        rec_state = None
    # RECORDING_METADATA: the other driver images' side file (calibration, device info).
    if env.get("RECORDING_METADATA"):
        problems.append(f"RECORDING_METADATA={shown(env['RECORDING_METADATA'])} is not used by this "
                        "driver; accepted: unset. A RoboSense capture needs no side file: the "
                        "calibration angles are in the sensor's DIFOP packets, which must be in the "
                        "capture")
    # RS-LiDAR-M1 jumbo packets: rs_driver reads such a capture with another reader
    # (input_pcap_jumbo.hpp: every UDP datagram, IP fragments reassembled, a sleep per packet),
    # which this check does not model and no test has played.
    if recording_mode and model is not None and model.lidar_type == "RSM1_JUMBO":
        problems.append(f"LIDAR_MODEL={shown(present['LIDAR_MODEL'])} cannot be used with "
                        "RECORDING_FILE: rs_driver reads a jumbo-packet capture with a different "
                        "reader (fragment reassembly, its own pacing) that this image does not "
                        "check or test; accepted with a recording: every other model")
    if path_ok and fmt:
        recording = Recording(file=rec_file, format=fmt, loop=loop, stamps=stamps, state_file=rec_state)

    # Unknown variables under this image's prefixes.
    for name in sorted(env):
        if name in KNOWN or not name.startswith(STRICT_PREFIXES):
            continue
        close = [ALIASES[name]] if name in ALIASES else difflib.get_close_matches(name, KNOWN, n=1,
                                                                                    cutoff=0.6)
        hint = f" (did you mean {close[0]}?)" if close else ""
        problems.append(f"{name} is not a variable this image knows{hint}; accepted: "
                        f"{', '.join(KNOWN)}")

    if problems:
        raise Refused(problems)
    assert model is not None and device_port is not None
    assert sensor is not None or recording is not None
    return Settings(model=model, sensor_ip=str(sensor) if sensor is not None else None,
                    sensor_id=sensor_id, data_port=data_port, device_port=device_port, host_ip=host_ip,
                    frame_id=frame_id, topic=topic, time_mode=time_mode, run_dir=run_dir,
                    sources=sources, recording=recording)


# --------------------------------------------------------------------------------------------
# The recording, checked before the driver starts. rs_driver's reader (src/rs_driver,
# driver/input/input_pcap.hpp, InputPcap) opens the file with libpcap's pcap_open_offline, so it
# reads classic pcap (microsecond or nanosecond, either byte order) and pcapng. It never reads a
# record's timestamp. It keeps the records libpcap's filter "udp dst port <msop_port>" (or
# <difop_port>) matches for the file's link type, and copies the payload from a fixed offset of 42
# bytes (ETH_HDR_LEN: Ethernet 14 + IPv4 20 + UDP 8), for the record's ORIGINAL length (header->len,
# not the captured length). So only an untagged Ethernet frame with a 20-byte IPv4 header, captured
# whole, is read right: any other link type, IPv6, IPv4 options or a record cut by the snap length
# is read from the wrong place or past its end; a VLAN-tagged frame is not matched at all (the
# filter has no "vlan" unless the vendor's use_vlan is set, which the contract does not render);
# IP fragments are not reassembled. A pcapng file whose interfaces differ in link type stops
# libpcap at the second interface, which the reader takes for the end of the file. What kind of
# packet a payload is the driver decides by its first bytes (lidar_driver_impl.hpp:
# 55 AA = MSOP, A5 FF = DIFOP, AA 55 = IMU; 5A FF with byte 5 = 1/3/2 for RS-AIRYLITE-ETH), not by
# its port. Everything it would misread is refused here, by name.
# --------------------------------------------------------------------------------------------

SCAN_BYTES = 64 * 1024 * 1024  # the content scan reads at most this much of the file
MAX_RECORD = 262144  # libpcap's MAXIMUM_SNAPLEN: a longer record is a corrupt file to it
LINKTYPE_ETHERNET = 1
LINKTYPE_NAMES = {0: "BSD loopback", 101: "raw IP", 108: "OpenBSD loopback", 113: "Linux cooked capture",
                  127: "802.11 radiotap", 228: "raw IPv4", 229: "raw IPv6",
                  276: "Linux cooked capture v2"}
PCAP_MAGICS = {  # the four classic magics libpcap reads: (byte order, timestamp resolution)
    b"\xd4\xc3\xb2\xa1": ("<", "microsecond"),
    b"\xa1\xb2\xc3\xd4": (">", "microsecond"),
    b"\x4d\x3c\xb2\xa1": ("<", "nanosecond"),
    b"\xa1\xb2\x3c\x4d": (">", "nanosecond"),
}
PCAPNG_MAGIC = b"\x0a\x0d\x0d\x0a"
MODIFIED_MAGICS = (b"\x34\xcd\xb2\xa1", b"\xa1\xb2\xcd\x34")


class _Capture:
    """Walks a pcap or pcapng file record by record. `problem` is set when libpcap could not open
    the file or would stop inside it for a reason worth a refusal."""

    def __init__(self, handle, size: int):
        self.handle = handle
        self.size = size
        self.container = None  # "pcap" or "pcapng"
        self.byte_order = None
        self.timestamps = None  # classic pcap only
        self.linktypes: list[int] = []  # link types, in order of first appearance
        self.problem: str | None = None
        self.records = 0
        self.cut_short_at: int | None = None
        self.offset = 0
        self._order = "<"
        self._interfaces: list[int] = []
        head = handle.read(4)
        if head == PCAPNG_MAGIC:
            self.container = "pcapng"
        elif head in PCAP_MAGICS:
            self.container = "pcap"
            self._order, self.timestamps = PCAP_MAGICS[head]
            self.byte_order = "little-endian" if self._order == "<" else "big-endian"
            rest = handle.read(20)
            if len(rest) < 20:
                self.problem = (f"is shorter than a pcap header ({4 + len(rest)} of 24 bytes); "
                                "accepted: a whole capture file")
                return
            # The whole 32-bit field: libpcap keeps a frame-check-sequence length in its upper
            # bits, and the reader would then copy four bytes too many.
            self.linktypes.append(struct.unpack(self._order + "I", rest[16:20])[0])
            self.offset = 24
        elif head in MODIFIED_MAGICS:
            self.problem = ("is a modified (Kuznetzov) pcap file, which this check does not read; "
                            "accepted: pcap or pcapng. Rewrite it on the host: editcap -F pcap IN OUT")
        else:
            self.problem = (f"is not a pcap or pcapng file (it starts {head.hex(' ') or 'empty'}); "
                            "accepted: a pcap (magic d4 c3 b2 a1, a1 b2 c3 d4, 4d 3c b2 a1 or "
                            "a1 b2 3c 4d) or pcapng (0a 0d 0d 0a) capture, not compressed")

    def packets(self, read_data: bool = True):
        """Yield (link type, original length, frame bytes or None, captured length) for each
        record from the current position on. With read_data False only the record headers are
        read (frame is None). A second call goes on where the first stopped."""
        if self.problem or self.container is None:
            return
        if self.container == "pcap":
            yield from self._pcap(read_data)
        else:
            yield from self._pcapng(read_data)

    def _cut(self) -> None:
        if self.cut_short_at is None:
            self.cut_short_at = self.offset

    def _pcap(self, read_data: bool):
        handle, order, linktype = self.handle, self._order, self.linktypes[0]
        while self.offset < self.size:
            handle.seek(self.offset)
            head = handle.read(16)
            if len(head) < 16:
                return self._cut()
            incl, orig = struct.unpack(order + "II", head[8:16])
            if incl > MAX_RECORD or self.offset + 16 + incl > self.size:
                return self._cut()
            frame = None
            if read_data:
                frame = handle.read(incl)
                if len(frame) < incl:
                    return self._cut()
            self.offset += 16 + incl
            self.records += 1
            yield linktype, orig, frame, incl

    def _pcapng(self, read_data: bool):
        handle = self.handle
        while self.offset < self.size:
            handle.seek(self.offset)
            head = handle.read(12)
            if len(head) < 12:
                return self._cut()
            if head[:4] == PCAPNG_MAGIC:  # a section header: its byte-order magic follows
                magic = head[8:12]
                if magic == b"\x4d\x3c\x2b\x1a":
                    order = "<"
                elif magic == b"\x1a\x2b\x3c\x4d":
                    order = ">"
                else:
                    self.problem = ("has a pcapng section header without the byte-order magic; "
                                    "accepted: a whole pcapng capture")
                    return
                name = "little-endian" if order == "<" else "big-endian"
                if self.byte_order is not None and name != self.byte_order:
                    self.problem = ("has pcapng sections of different byte orders, which libpcap does "
                                    "not read; rewrite it on the host: editcap -F pcap IN OUT")
                    return
                self._order, self.byte_order = order, name
                self._interfaces = []
            order = self._order
            block_type, total = struct.unpack(order + "II", head[:8])
            if total < 12 or total % 4 or self.offset + total > self.size:
                return self._cut()
            body = total - 12  # after type and length, before the trailing length
            handle.seek(self.offset + 8)
            if block_type == 1:  # interface description: link type, reserved, snap length
                data = handle.read(8) if body >= 8 else b""
                if len(data) < 8:
                    return self._cut()
                linktype = struct.unpack(order + "H", data[:2])[0]
                self._interfaces.append(linktype)
                if linktype not in self.linktypes:
                    self.linktypes.append(linktype)
            elif block_type in (6, 2, 3):  # enhanced, obsolete and simple packet blocks
                if block_type == 3:
                    fixed = handle.read(4) if body >= 4 else b""
                    if len(fixed) < 4:
                        return self._cut()
                    interface, orig = 0, struct.unpack(order + "I", fixed)[0]
                    incl = min(orig, body - 4)
                else:
                    fixed = handle.read(20) if body >= 20 else b""
                    if len(fixed) < 20:
                        return self._cut()
                    if block_type == 6:
                        interface, _, _, incl, orig = struct.unpack(order + "IIIII", fixed)
                    else:
                        interface, _, _, _, incl, orig = struct.unpack(order + "HHIIII", fixed)
                if incl > body - len(fixed) or incl > MAX_RECORD:
                    return self._cut()
                if interface >= len(self._interfaces):
                    self.problem = ("has a pcapng packet for an interface the file does not "
                                    "describe; accepted: a whole pcapng capture")
                    return
                frame = None
                if read_data:
                    frame = handle.read(incl)
                    if len(frame) < incl:
                        return self._cut()
                self.offset += total
                self.records += 1
                yield self._interfaces[interface], orig, frame, incl
                continue
            self.offset += total


def packet_kind(payload: bytes) -> str | None:
    """What LidarDriverImpl::internalProcessPacket takes a UDP payload for: msop, difop, imu or
    None (dropped)."""
    head = payload[:2]
    if head == b"\x55\xaa":
        return "msop"
    if head == b"\xa5\xff":
        return "difop"
    if head == b"\xaa\x55":
        return "imu"
    if head == b"\x5a\xff" and len(payload) > 5:  # RS-AIRYLITE-ETH: the kind is byte 5
        return {1: "msop", 3: "difop", 2: "imu"}.get(payload[5])
    return None


def _udp_of(frame: bytes):
    """The UDP datagram in an Ethernet frame: (tagged, source address, destination port, payload,
    why the reader misreads it or None), or None when the frame holds none. tagged: one or more
    802.1Q/802.1ad tags (the reader's filter does not match such a frame)."""
    if len(frame) < 14:
        return None
    at = 12
    tagged = False
    ether_type = struct.unpack_from("!H", frame, at)[0]
    while ether_type in (0x8100, 0x88A8) and len(frame) >= at + 6:
        tagged = True
        at += 4
        ether_type = struct.unpack_from("!H", frame, at)[0]
    ip = at + 2
    if ether_type == 0x0800 and len(frame) >= ip + 20 and frame[ip] >> 4 == 4 and frame[ip + 9] == 17:
        ihl = (frame[ip] & 0x0F) * 4
        fragment = struct.unpack_from("!H", frame, ip + 6)[0]
        if fragment & 0x1FFF:
            return None  # a later fragment: no UDP header, the filter does not match it
        udp = ip + ihl
        if ihl < 20 or len(frame) < udp + 8:
            return None
        why = None
        if fragment & 0x2000:
            why = "IP fragments (the reader does not reassemble them)"
        elif ihl != 20:
            why = f"IPv4 options (a {ihl}-byte header; the reader assumes 20)"
        source = ".".join(str(b) for b in frame[ip + 12:ip + 16])
        return tagged, source, struct.unpack_from("!H", frame, udp + 2)[0], frame[udp + 8:], why
    if ether_type == 0x86DD and len(frame) >= ip + 48 and frame[ip + 6] == 17:
        udp = ip + 40
        source = frame[ip + 8:ip + 24].hex()
        return (tagged, source, struct.unpack_from("!H", frame, udp + 2)[0], frame[udp + 8:],
                "IPv6 (the reader assumes a 20-byte IPv4 header)")
    return None


def _fs_path(path: str) -> str:
    return RECORDINGS_FS_ROOT.rstrip("/") + "/" + path[len(RECORDINGS_DIR):]


def _open_checked(name: str, path: str):
    """(problem or None, open binary handle, os.stat_result) for a file under RECORDINGS_DIR: it
    exists, is no link out of the directory, is a regular file and can be read."""
    fs_path = _fs_path(path)
    root = os.path.realpath(RECORDINGS_FS_ROOT)
    real = os.path.realpath(fs_path)
    if not os.path.lexists(fs_path):
        return (f"{name} does not exist; accepted: a capture file mounted at {RECORDINGS_DIR} (for "
                "example a read-only bind mount of the host's recordings directory)"), None, None
    if not real.startswith(root.rstrip("/") + "/"):
        return f"{name} is a link out of {RECORDINGS_DIR}; accepted: a file inside it", None, None
    try:
        info = os.stat(real)
    except OSError as exc:
        return (f"{name} cannot be read ({exc.strerror}) as uid {os.getuid()}; accepted: a regular "
                "file readable by the driver's user"), None, None
    if not stat.S_ISREG(info.st_mode):
        return f"{name} is not a regular file; accepted: a capture file", None, None
    try:
        handle = open(real, "rb")
    except OSError as exc:
        return (f"{name} cannot be read ({exc.strerror}) as uid {os.getuid()}; accepted: a regular "
                "file readable by the driver's user (for example mode 0644)"), None, None
    return None, handle, info


def _ports_text(counter: Counter) -> str:
    return ", ".join(f"{port} ({n} packets)" for port, n in counter.most_common(5))


def inspect_recording(rec: Recording, data_port: int, device_port: int, model: Model,
                      limit: int = SCAN_BYTES) -> tuple[list[str], dict]:
    """Problems with the recording (one line each, naming RECORDING_FILE or RECORDING_FORMAT), and
    what the check found. Reads the header and the records up to `limit` bytes into the file, then
    follows the record headers alone to the end."""
    name = f"RECORDING_FILE={shown(rec.file)}"
    problem, handle, info = _open_checked(name, rec.file)
    if problem:
        return [problem], {}
    with handle:
        capture = _Capture(handle, info.st_size)
        if capture.problem:
            return [f"{name} {capture.problem}"], {}
        if capture.container != rec.format:
            return [f"RECORDING_FORMAT={rec.format} but {name} is a {capture.container} file; "
                    f"accepted: RECORDING_FORMAT={capture.container} for this file (the driver "
                    "reads both; no conversion is needed)"], {}
        ports: Counter[int] = Counter()  # UDP destination ports of the frames the reader's filter sees
        tagged_ports: Counter[int] = Counter()  # ... of VLAN-tagged frames (not matched by it)
        msop_ports: Counter[int] = Counter()  # where MSOP-looking payloads go
        difop_ports: Counter[int] = Counter()
        sources: Counter[str] = Counter()  # senders of MSOP packets to DATA_PORT
        misread: Counter[str] = Counter()
        to_data = msop = to_device = difop = truncated = 0
        whole = True
        for linktype, orig, frame, incl in capture.packets():
            if linktype != LINKTYPE_ETHERNET:
                break
            found = _udp_of(frame)
            if found is not None:
                tagged, source, port, payload, why = found
                kind = packet_kind(payload)
                if tagged:
                    tagged_ports[port] += 1
                else:
                    ports[port] += 1
                    if kind == "msop":
                        msop_ports[port] += 1
                    elif kind == "difop":
                        difop_ports[port] += 1
                    if port in (data_port, device_port):
                        if incl < orig:
                            truncated += 1
                        if why:
                            misread[why] += 1
                    if port == data_port:
                        to_data += 1
                        if kind == "msop":
                            msop += 1
                            sources[source] += 1
                    elif port == device_port:
                        to_device += 1
                        if kind == "difop":
                            difop += 1
            if capture.offset >= limit:
                whole = capture.offset >= info.st_size
                break
        scanned_packets, scanned_bytes = capture.records, capture.offset
        if not capture.problem and all(lt == LINKTYPE_ETHERNET for lt in capture.linktypes):
            for _ in capture.packets(read_data=False):  # the rest: record headers only
                pass
        if capture.problem:
            return [f"{name} {capture.problem}"], {}
    if not capture.linktypes:
        return [f"{name} describes no capture interface; accepted: a whole pcapng capture"], {}
    bad = [lt for lt in capture.linktypes if lt != LINKTYPE_ETHERNET]
    if bad:
        known = LINKTYPE_NAMES.get(bad[0])
        return [f"{name} has link type {bad[0]}" + (f" ({known})" if known else "")
                + "; the driver reads every record as an untagged Ethernet frame and would misread "
                "it; accepted: link type 1 (Ethernet) on every interface of the file. Record on the "
                "sensor's Ethernet interface (tcpdump -i <interface>, not -i any, which writes "
                "Linux cooked capture)"], {}
    where = "" if whole else f" in its first {scanned_bytes // (1024 * 1024)} MiB"
    facts = {
        "container": capture.container, "byte_order": capture.byte_order,
        "timestamps": capture.timestamps or "per interface (pcapng)", "linktype": "1 (Ethernet)",
        "bytes": info.st_size, "scanned_packets": scanned_packets, "scanned_whole_file": whole,
        "records": capture.records, "cut_short_at": capture.cut_short_at,
        "udp_packets_to_data_port": to_data, "msop_packets": msop,
        "udp_packets_to_device_port": to_device, "difop_packets": difop,
        "udp_destination_ports": {str(p): n for p, n in ports.most_common(5)},
    }
    problems: list[str] = []
    if to_data == 0:
        if tagged_ports.get(data_port):
            return [f"{name}: its {tagged_ports[data_port]} UDP packets to DATA_PORT {data_port}{where} "
                    "are VLAN-tagged (802.1Q), and the driver's reader matches untagged frames only; "
                    "accepted: an untagged capture. Strip the tag on the host: tcprewrite "
                    "--enet-vlan=del -i IN -o OUT"], facts
        held = (f"the UDP destination ports it holds: {_ports_text(ports)}" if ports else
                "it holds no UDP packets the driver reads")
        hint = ""
        if msop_ports:
            port = msop_ports.most_common(1)[0][0]
            hint = f" (RoboSense MSOP packets go to port {port}: set DATA_PORT={port})"
        return [f"{name} has no UDP packet to DATA_PORT {data_port}{where} ({scanned_packets} packets "
                f"read); {held}. Accepted: set DATA_PORT to the port the sensor sent its data "
                f"to{hint}"], facts
    if msop == 0:
        hint = ""
        if msop_ports:
            port = msop_ports.most_common(1)[0][0]
            hint = f"; RoboSense MSOP packets go to port {port}: set DATA_PORT={port}"
        problems.append(f"{name} has {to_data} UDP packets to DATA_PORT {data_port}{where}, none of "
                        "them a RoboSense MSOP packet (starting 55 aa, or 5a ff for RS-AIRYLITE-ETH); "
                        f"accepted: a capture of the sensor's point data{hint}")
    if truncated:
        problems.append(f"{name}: {truncated} packets to DATA_PORT {data_port} or DEVICE_PORT "
                        f"{device_port}{where} were captured cut short (snap length below the packet "
                        "size); the driver reads each for its original length, past what the file "
                        "holds. Record with tcpdump -s 0")
    for why, n in misread.most_common():
        problems.append(f"{name}: {n} packets to DATA_PORT {data_port} or DEVICE_PORT {device_port}"
                        f"{where} use {why}; the driver reads the payload at a fixed offset and would "
                        "misread them; accepted: untagged Ethernet, IPv4 without options, "
                        "unfragmented UDP")
    if len(sources) > 1:
        senders = ", ".join(f"{a} ({n} packets)" for a, n in sources.most_common(5))
        problems.append(f"{name} holds MSOP packets to DATA_PORT {data_port} from {len(sources)} "
                        f"senders{where}: {senders}. The driver does not tell senders apart and would "
                        "decode them into one cloud; accepted: a capture of one sensor. Cut it on the "
                        "host: tcpdump -r IN -w OUT 'src host <the sensor>'")
    if difop == 0 and model.needs_difop:
        if difop_ports:
            port = difop_ports.most_common(1)[0][0]
            problems.append(f"{name} has no DIFOP packet to DEVICE_PORT {device_port}{where}; its DIFOP "
                            f"packets (starting a5 ff) go to port {port}. Accepted: set "
                            f"DEVICE_PORT={port}")
        else:
            problems.append(f"{name} has MSOP packets to DATA_PORT {data_port} but no DIFOP packet "
                            f"(starting a5 ff) to DEVICE_PORT {device_port} or any other port{where}. "
                            f"{model.label} takes its calibration angles from the sensor's DIFOP "
                            "packets and the driver makes no cloud without them; accepted: a capture "
                            "of both ports. Record with tcpdump -s 0 -i <interface> -w OUT.pcap "
                            f"'udp and (dst port {data_port} or dst port {device_port})'")
    return problems, facts


def inspect(s: Settings) -> list[str]:
    """The recording's file, before the driver starts (run and check). Fills its facts."""
    if s.recording is None:
        return []
    problems, s.recording.facts = inspect_recording(s.recording, s.data_port, s.device_port, s.model)
    return problems


# --------------------------------------------------------------------------------------------
# Rendering: the vendor's config/config.yaml with the contract's keys replaced.
# --------------------------------------------------------------------------------------------


def contract_values(s: Settings) -> list[tuple[str, str, str]]:
    """(key, YAML value, why) for every key of the vendor file the contract sets, in file order."""
    rec = s.recording
    if rec:
        # A recording's stamps are RECORDING_STAMPS' choice, not TIME_MODE's: now = the host clock
        # when the frame's first packet is decoded (the reader paces the frames), recorded = the
        # sensor's clock in the packets.
        clock = ("true" if rec.stamps == "recorded" else "false", f"RECORDING_STAMPS {rec.stamps}")
    else:
        clock = ("false" if s.time_mode == "host" else "true", f"TIME_MODE {s.time_mode}")
    values = [
        ("msg_source", "3" if rec else "1", "a capture file (libpcap)" if rec else "online sensor (UDP)"),
        ("send_packet_ros", "false", "no packet topic"),
        ("send_point_cloud_ros", "true", "point clouds on ROS 2"),
        ("lidar_type", s.model.lidar_type, f"LIDAR_MODEL {s.model.key} = {s.model.label}"),
        ("msop_port", str(s.data_port), "DATA_PORT"),
        ("difop_port", str(s.device_port), "DEVICE_PORT"),
        ("imu_port", "0", "no IMU (the image is built without IMU parsing)"),
        ("max_distance", repr(s.model.max_distance), "the vendor's limit for this model"),
        ("use_lidar_clock",) + clock,
    ]
    if rec:
        values += [
            ("pcap_repeat", "true" if rec.loop else "false", f"RECORDING_LOOP {int(rec.loop)}"),
            # The vendor's value; the node measures the capture's frame period at start and sets
            # the rate that plays it in real time (src/source/recording_probe.hpp).
            ("pcap_rate", "1.0", "replaced by the node with the capture's measured frame rate"),
            ("pcap_path", json.dumps(rec.file), "RECORDING_FILE"),
        ]
    values += [
        ("ros_frame_id", json.dumps(s.frame_id), "FRAME_ID"),
        ("ros_send_point_cloud_topic", json.dumps(s.topic), "POINTCLOUD_TOPIC"),
    ]
    return values


# The keys only a recording renders (every other key is the same as live for the same sensor).
RECORDING_ONLY_KEYS = ("msg_source", "use_lidar_clock", "pcap_repeat", "pcap_rate", "pcap_path")


def _key_re(key: str) -> re.Pattern:
    return re.compile(rf"^([ \t]*(?:- )?{re.escape(key)}:)[ \t]*[^#\n]*?[ \t]*(#.*)?$", re.M)


def render(s: Settings, vendor: str) -> str:
    """The vendor file with the contract's keys replaced. Raises ValueError when a key is missing
    from the vendor file or there more than once (the image build runs selfcheck for this)."""
    text = vendor
    for key, value, why in contract_values(s):
        pattern = _key_re(key)
        found = pattern.findall(text)
        if len(found) != 1:
            raise ValueError(f"the vendor config has {len(found)} '{key}:' lines, expected 1")
        # The vendor's comment stays; what the contract set and why is in the header.
        text = pattern.sub(lambda m: f"{m.group(1)} {value}" + (f"  {m.group(2)}" if m.group(2) else ""),
                           text)
    rec = s.recording
    if rec:
        head = [
            "# Rendered from the environment by the rslidar-driver image entrypoint; do not edit.",
            f"# LIDAR_MODEL {s.model.key} = {s.model.label} ({s.model.kind}, lidar_type "
            f"{s.model.lidar_type}); SENSOR_IP {s.sensor_ip or 'not set'} (not contacted: the driver "
            "reads a recording)",
            f"# RECORDING_FILE {rec.file} ({rec.format}, "
            + ("in a loop" if rec.loop else "played once, then the node stays up and publishes nothing")
            + "): msg_source 3, rs_driver reads the file with libpcap and opens no socket",
            f"# RECORDING_STAMPS {rec.stamps}: "
            + ("clouds are stamped with the host clock when their first packet is read; the reader "
               "plays the frames at the capture's own frame rate" if rec.stamps == "now" else
               "clouds are stamped with the packets' own time (the sensor's clock when the capture "
               "was made); each loop goes back in time"),
            f"# TIME_MODE {s.time_mode}: not used with a recording (RECORDING_STAMPS decides the stamps)",
            "# RECORDING_STATE_FILE " + (f"{rec.state_file}: playback state (playing/ended, loops) "
                                         "written there" if rec.state_file else "unset: no state file"),
        ]
        f = rec.facts
        if f:
            head.append(f"# Found ({f['container']}, {f['records']} records, {f['bytes']} bytes"
                        + ("" if f["scanned_whole_file"] else
                           f", the first {f['scanned_packets']} records scanned")
                        + f"): {f['msop_packets']} MSOP packets to DATA_PORT {s.data_port}, "
                        f"{f['difop_packets']} DIFOP packets to DEVICE_PORT {s.device_port}"
                        + ("" if f["difop_packets"] or s.model.needs_difop else
                           f" ({s.model.label} decodes without them)"))
    else:
        head = [
            "# Rendered from the environment by the rslidar-driver image entrypoint; do not edit.",
            f"# LIDAR_MODEL {s.model.key} = {s.model.label} ({s.model.kind}, lidar_type "
            f"{s.model.lidar_type}); SENSOR_IP {s.sensor_ip} (the driver listens on its ports for any "
            "sender; it does not filter by address)",
            f"# TIME_MODE {s.time_mode}: "
            + ("points are stamped with the host's receive time" if s.time_mode == "host" else
               "points are stamped with the sensor's own clock; the sensor must be set to this time "
               "source"),
        ]
    if s.host_ip:
        head.append(f"# HOST_IP {s.host_ip}: checked against SENSOR_IP; the driver listens on all "
                    "addresses")
    head.append(f"# topic {s.resolved_topic}, frame {s.frame_id}")
    return "\n".join(head) + "\n" + text


def node_argv(s: Settings) -> list[str]:
    argv = [DRIVER_NODE, "--ros-args"]
    if s.sensor_id:
        argv += ["-r", f"__ns:={s.namespace}"]
    argv += ["-p", f"config_path:={s.config_path}"]
    if s.recording:
        # Metrolla parameters of the node (node/rslidar_sdk_node.cpp, src/source/source_driver.hpp):
        # with a recording it measures the capture's frame rate and plays at it, counts the loops,
        # and logs the end of a single play once.
        argv += ["-p", "metrolla_recording:=true"]
        if s.recording.state_file:
            argv += ["-p", f"recording_state_file:={s.recording.state_file}"]
    return argv


def describe(s: Settings) -> dict:
    return {
        "model": {"key": s.model.key, "label": s.model.label, "lidar_type": s.model.lidar_type},
        "sensor_ip": s.sensor_ip,
        "data_port": s.data_port,
        "device_port": s.device_port,
        "topic": s.resolved_topic,
        "frame_id": s.frame_id,
        "time_mode": s.time_mode,
        "config_file": s.config_path,
        "config": {k: v for k, v, _ in contract_values(s)},
        "argv": node_argv(s),
        "sources": dict(sorted(s.sources.items())),
        "recording": None if s.recording is None else {
            "file": s.recording.file, "format": s.recording.format, "loop": s.recording.loop,
            "stamps": s.recording.stamps, "state_file": s.recording.state_file,
            "found": s.recording.facts,
        },
    }


# --------------------------------------------------------------------------------------------
# Command line.
# --------------------------------------------------------------------------------------------


def refuse(problems: list[str], as_json: bool = False) -> int:
    if as_json:
        print(json.dumps({"refused": problems}, indent=2))
    for problem in problems:
        print(f"{PROG}: refusing to start: {problem}", file=sys.stderr)
    return EXIT_REFUSED


def read_vendor() -> str:
    with open(VENDOR_CONFIG, encoding="utf-8") as handle:
        return handle.read()


def write_config(s: Settings, text: str) -> None:
    os.makedirs(s.run_dir, mode=0o700, exist_ok=True)
    tmp = s.config_path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as handle:
        handle.write(text)
    os.replace(tmp, s.config_path)


def rfc3339(when: float) -> str:
    """UTC, whole seconds: 2026-12-04T23:10:05Z (the node writes the same form)."""
    return time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(when))


def write_state(path: str, doc: dict) -> None:
    """Write the playback state atomically: a temporary file in the same directory, fsync, then
    rename, so a reader sees the old or the new file, never a part. The node (C++) does the same."""
    fs_path = STATE_FS_ROOT.rstrip("/") + "/" + path[len(STATE_DIR):]
    directory = os.path.dirname(fs_path)
    fd, tmp = tempfile.mkstemp(prefix="." + os.path.basename(fs_path) + ".", suffix=".tmp", dir=directory)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as handle:
            handle.write(json.dumps(doc) + "\n")
            handle.flush()
            os.fsync(handle.fileno())
        os.chmod(tmp, 0o644)
        os.replace(tmp, fs_path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def exec_env(env: Mapping[str, str]) -> dict[str, str]:
    """The driver's environment: ROS_HOME and ROS_LOG_DIR default under /tmp, so an arbitrary
    uid with a read-only root filesystem and a tmpfs on /tmp can log."""
    out = dict(env)
    out.setdefault("ROS_HOME", DEFAULT_ROS_HOME)
    out.setdefault("ROS_LOG_DIR", out["ROS_HOME"].rstrip("/") + "/log")
    return out


def _settings_and_text(env: Mapping[str, str], as_json: bool = False):
    try:
        s = parse(env)
        problems = inspect(s)
        if problems:
            raise Refused(problems)
    except Refused as exc:
        return None, None, refuse(exc.problems, as_json)
    try:
        text = render(s, read_vendor())
    except (OSError, ValueError) as exc:
        return None, None, refuse([f"cannot render the driver config from the vendor file "
                                   f"({exc}); a broken image"], as_json)
    return s, text, EXIT_OK


def cmd_run(env: Mapping[str, str]) -> int:
    s, text, code = _settings_and_text(env)
    if s is None:
        return code
    child_env = exec_env(env)
    rec = s.recording
    if rec and rec.state_file:
        started = rfc3339(time.time())
        try:
            write_state(rec.state_file, {"state": "playing", "loops_done": 0, "started_at": started})
        except OSError as exc:
            return refuse([f"RECORDING_STATE_FILE={shown(rec.state_file)} cannot be written "
                           f"({exc.strerror}) as uid {os.getuid()}; accepted: a writable directory "
                           f"mounted at {STATE_DIR} (for example a tmpfs or a volume)"])
        child_env[STARTED_AT_ENV] = started
    try:
        write_config(s, text)
        os.makedirs(child_env["ROS_LOG_DIR"], exist_ok=True)
    except OSError as exc:
        return refuse([f"cannot write {exc.filename or s.run_dir} ({exc.strerror}) as uid "
                       f"{os.getuid()}; accepted: a writable /tmp, for example docker run "
                       "--tmpfs /tmp or compose 'tmpfs: [/tmp]' with a read-only root filesystem "
                       "(or point RSLIDAR_RUN_DIR and ROS_LOG_DIR at a writable volume)"])
    if rec:
        print(f"{PROG}: RoboSense {s.model.label} recording {rec.file} ({rec.format}, "
              f"{'loop' if rec.loop else 'played once'}, stamps {rec.stamps}), data port "
              f"{s.data_port}, device port {s.device_port}, topic {s.resolved_topic}, frame "
              f"{s.frame_id}, config {s.config_path}, no sensor contacted", file=sys.stderr, flush=True)
    else:
        print(f"{PROG}: RoboSense {s.model.label} at {s.sensor_ip}, data port {s.data_port}, device "
              f"port {s.device_port}, topic {s.resolved_topic}, frame {s.frame_id}, time "
              f"{s.time_mode}, config {s.config_path}", file=sys.stderr, flush=True)
    argv = node_argv(s)
    try:
        os.execve(argv[0], argv, child_env)
    except OSError as exc:
        print(f"{PROG}: cannot start the driver {argv[0]}: {exc.strerror} (a broken image)",
              file=sys.stderr)
    return EXIT_REFUSED  # reached only when execve failed


def cmd_check(env: Mapping[str, str], as_json: bool) -> int:
    s, text, code = _settings_and_text(env, as_json)
    if s is None:
        return code
    if as_json:
        out = describe(s)
        out["config_yaml"] = text
        print(json.dumps(out, indent=2))
    else:
        sys.stdout.write(text)
        print("# exec: " + " ".join(node_argv(s)))
    return EXIT_OK


def cmd_selfcheck(env: Mapping[str, str]) -> int:
    """Every model renders against the vendor file in this image, and (when PyYAML is there, as
    in the image) the rendered file parses and holds the contract's values."""
    vendor = read_vendor()
    try:
        import yaml  # noqa: PLC0415 - optional, present in the ROS image
    except ImportError:
        yaml = None
    for model in MODELS_LIST:
        s = parse({"LIDAR_MODEL": model.key, "SENSOR_IP": "192.168.1.200"})
        text = render(s, vendor)
        if yaml is not None:
            doc = yaml.safe_load(text)
            drv = doc["lidar"][0]["driver"]
            ros = doc["lidar"][0]["ros"]
            assert len(doc["lidar"]) == 1
            assert doc["common"]["msg_source"] == 1 and doc["common"]["send_packet_ros"] is False
            assert drv["lidar_type"] == model.lidar_type and drv["msop_port"] == DEFAULT_DATA_PORT
            assert drv["difop_port"] == model.difop_port and drv["use_lidar_clock"] is False
            assert ros["ros_frame_id"] == DEFAULT_FRAME_ID
            assert ros["ros_send_point_cloud_topic"] == DEFAULT_TOPIC
        if model.lidar_type == "RSM1_JUMBO":
            continue  # refused with a recording
        # Recording mode: the vendor file must have the reader's three keys exactly once too.
        path = RECORDINGS_DIR + "selfcheck.pcap"
        s = parse({"LIDAR_MODEL": model.key, "RECORDING_FILE": path, "RECORDING_FORMAT": "pcap",
                   "RECORDING_LOOP": "0", "RECORDING_STAMPS": "recorded"})
        text = render(s, vendor)
        if yaml is not None:
            doc = yaml.safe_load(text)
            drv = doc["lidar"][0]["driver"]
            assert doc["common"]["msg_source"] == 3 and drv["lidar_type"] == model.lidar_type
            assert drv["pcap_path"] == path and drv["pcap_repeat"] is False
            assert drv["pcap_rate"] == 1.0 and drv["use_lidar_clock"] is True
    print(f"{PROG}: selfcheck ok: {len(MODELS_LIST)} models render against {VENDOR_CONFIG}"
          + ("" if yaml is not None else " (YAML not parsed: no PyYAML)"))
    return EXIT_OK


USAGE = (f"usage: {PROG} [run | check [--json] | selfcheck]  (configuration from the environment; "
         "see docs/METROLLA_DRIVER_CONTRACT.md)")


# The image's CMD (Dockerfile): with the switch on it means "run", so an image started without a
# command runs the contract.
IMAGE_CMD = ["ros2", "launch", "rslidar_sdk", "start.py"]


def main(argv: list[str], env: Mapping[str, str]) -> int:
    if not argv or argv == ["run"] or argv == IMAGE_CMD:
        return cmd_run(env)
    if argv[0] == "check" and argv[1:] in ([], ["--json"]):
        return cmd_check(env, argv[1:] == ["--json"])
    if argv == ["selfcheck"]:
        return cmd_selfcheck(env)
    if argv[0] in ("-h", "--help", "help"):
        print(USAGE)
        return EXIT_OK
    print(f"{PROG}: unknown command {shown(' '.join(argv))}; {USAGE}. To run something else in "
          "this image, override the entrypoint", file=sys.stderr)
    return EXIT_REFUSED


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:], os.environ))
