# Metrolla driver contract (RoboSense image)

The image `ghcr.io/metrolla-inc/rslidar_drivers` (built from `Dockerfile` on `main`) takes its
settings from the environment the same way as the other Metrolla driver images (Seyond, Hesai,
LSLiDAR, Quanergy, Ouster), and refuses a value it does not understand.

The contract is **opt-in**. Without `METROLLA_DRIVER_CONTRACT` (or with it empty or `0`) the image
behaves as the released `v1.5.18` image: `ros_entrypoint.sh` is the v1.5.18 file with one block in
front of it (tests/legacy pins this byte for byte), and the image's entrypoint, command, user and
workdir are unchanged. No fleet runs this image today (balena-fleets, balena-fleets-metrollaprod
and core_system_containers, every branch, checked 22 Nov 2026). The driver inside is rs_driver
1.5.20 from this release on: see docs/VENDOR_DIFF.md for what that changes.

## Switch

| `METROLLA_DRIVER_CONTRACT` | Behaviour |
|---|---|
| unset, empty, `0` | legacy: the v1.5.18 entrypoint runs the command (default `ros2 launch rslidar_sdk start.py`, which reads the vendor's `config/config.yaml` baked into the image: RSM1, ports 6699/7788, `/rslidar_points`, frame `rslidar`, sensor clock) |
| `1` | contract: the environment below is checked, the driver's config rendered, the driver started |
| anything else | refused, exit 1 |

## Variables (with `METROLLA_DRIVER_CONTRACT=1`)

| Variable | Required | Accepted | Default | Becomes |
|---|---|---|---|---|
| `LIDAR_MODEL` | yes | one of the models below; any case, `_` or `-`, optional `robosense-` prefix; the driver's `rs` may be written `rs-`/`rslidar-` or left out before a letter (`rshelios`, `RS-Helios`, `helios`, `RSLIDAR-M1`, `m1`) | - | `lidar_type` |
| `SENSOR_IP` | yes (optional with `RECORDING_FILE`) | the sensor's IPv4 address | - | logged and written in the rendered file only: rs_driver listens on its ports and cannot filter by sender, so **each sensor on a host needs its own ports** |
| `SENSOR_ID` | no | `[a-z][a-z0-9_]{0,30}`, no `__` | none | ROS namespace `/<SENSOR_ID>` (default `/`) |
| `DATA_PORT` | no | 1024-65535 | `6699` | `msop_port` (point data, MSOP) |
| `DEVICE_PORT` | no | 1024-65535, not `DATA_PORT` | `7788` (`7766` for `rsemx`); **required when `DATA_PORT` is not 6699** | `difop_port` (device info and calibration, DIFOP) |
| `HOST_IP` | no | IPv4, optional `/1`-`/32`; not the sensor's address; with a prefix the sensor must be in the subnet | none | checked only; the driver listens on all addresses (a socket bound to one address would miss a sensor sending to broadcast) |
| `FRAME_ID` | no | `[A-Za-z_][A-Za-z0-9_]{0,63}` | `rslidar` | `ros_frame_id` (the cloud's `header.frame_id`) |
| `POINTCLOUD_TOPIC` | no | a ROS topic name, absolute or relative to the namespace | `rslidar_points` (`/rslidar_points`, or `/<SENSOR_ID>/rslidar_points`) | `ros_send_point_cloud_topic` |
| `TIME_MODE` | no | `host`, `sensor`, `gps`, `ptp` (any case); `ntp` refused | `host` | `use_lidar_clock`: host = false (stamps are the host's receive time of the frame's first packet, less one packet's duration); sensor/gps/ptp = true (stamps are the sensor's clock from the packets; the sensor must be set to that time source on its own web page: the driver never configures the sensor) |
| `PUBLISH_SCAN` | no | false values only | false | - (no laser scan output) |
| `RSLIDAR_RUN_DIR` | no | absolute path | `/tmp/rslidar` | where `config.yaml` is written |
| `DUAL_LIDAR` | no | false values only (empty = false) | false | - (one container per sensor) |
| `RECORDING_FILE` | no | an absolute path under `/var/lib/metrolla/recordings/` (letters, digits, `_ . - /`, no `.`/`..` components, at most 255 characters), a readable regular file there that passes the check below | unset = live sensor | `msg_source: 3`, `pcap_path` (recording playback, below); no sensor is contacted |
| `RECORDING_FORMAT` | with `RECORDING_FILE` | `pcap` or `pcapng` (any case); the file's magic must match | - | a check; refused without `RECORDING_FILE` |
| `RECORDING_LOOP` | no | `1` or `0` | `1` | `pcap_repeat: true` / `false`; refused without `RECORDING_FILE` |
| `RECORDING_STAMPS` | no | `now` or `recorded` (any case) | `now` | `use_lidar_clock: false` (the host clock) / `true` (the packets' own time); refused without `RECORDING_FILE` |
| `RECORDING_STATE_FILE` | no | `/run/metrolla/recording-state/<name>.json` (name of letters, digits, `_ . -`) in a writable directory | unset = no state file | the playback state (below); refused without `RECORDING_FILE` |
| `RECORDING_METADATA` | - | never: refused by name | - | this driver has no side file (the calibration angles are in the capture's DIFOP packets) |

Why `DEVICE_PORT` is required with a moved `DATA_PORT`: rs_driver binds its ports with
`SO_REUSEADDR`, so two drivers on one host can both bind 7788 and the second silently takes the
other sensor's DIFOP packets, i.e. its calibration angles. A second sensor therefore needs its own
pair, set on the sensor and here.

Models (every `lidar_type` rs_driver 1.5.20 accepts; the vendor's product names from rs_driver's
README):

| `LIDAR_MODEL` | Product | Kind |
|---|---|---|
| `rs16` | RS-LiDAR-16 | mechanical |
| `rs32` | RS-LiDAR-32 | mechanical |
| `rsbp` | RS-Bpearl | mechanical |
| `rshelios` | RS-Helios | mechanical |
| `rshelios-16p` | RS-Helios-16P | mechanical |
| `rs128` | RS-Ruby-128 | mechanical |
| `rs80` | RS-Ruby-80 | mechanical |
| `rs48` | RS-Ruby-48 | mechanical |
| `rsp128` | RS-Ruby-Plus-128 | mechanical |
| `rsp80` | RS-Ruby-Plus-80 | mechanical |
| `rsp48` | RS-Ruby-Plus-48 | mechanical |
| `rsairy` | RS-LiDAR-AIRY | mechanical |
| `rsairylite-eth` | RS-LiDAR-AIRYLITE-ETH (new in 1.5.20) | mechanical |
| `rsfairy` | RS-LiDAR-FAIRY (new in 1.5.19) | mechanical |
| `rsm1` | RS-LiDAR-M1 | solid-state |
| `rsm1-jumbo` | RS-LiDAR-M1 sending jumbo packets | solid-state |
| `rsm2` | RS-LiDAR-M2 | solid-state |
| `rsm3` | RS-LiDAR-M3 | solid-state |
| `rse1` | RS-LiDAR-E1 | solid-state |
| `rsmx` | RS-LiDAR-MX | solid-state |
| `rsemx` | RS-LiDAR-EMX (new in 1.5.19; DIFOP default 7766, max distance 300 m) | solid-state |

Fixed in contract mode (the rest of the vendor's `config/config.yaml` is kept as it is):
`msg_source: 1` (UDP from the sensor), `send_packet_ros: false`, `send_point_cloud_ros: true`,
`imu_port: 0` (the image is built without IMU parsing), `max_distance` 200 m (300 m for `rsemx`, as
the vendor's comment says), `min_distance` 0.2 m, `dense_points: false` (NaN points kept, so a
mechanical model's cloud is organised: `height` x `width` = lasers x blocks), `ts_first_point: true`
(the stamp is the frame's first point), `start_angle` 0 / `end_angle` 360, `wait_for_difop` true
(rs_driver's default: no cloud until the sensor's calibration has arrived). Point type XYZI
(fields `x`, `y`, `z`, `intensity`, float32, point_step 16), as the v1.5.18 build. QoS: reliable,
keep last 100 (the vendor's `ros_queue_length`).

Refusals: every problem is one line on stderr starting `rslidar-driver: refusing to start:`, all
problems at once, exit 1. A legacy or vendor name (`SENSOR_TYPE`, `SENSOR_PORT`, `LIDAR_TYPE`,
`LIDAR_IP`, `MSOP_PORT`, `DIFOP_PORT`, `HOST_ADDRESS`, `ROS_FRAME_ID`, `USE_LIDAR_CLOCK`, ...) is
refused with the contract's name; an unknown variable under the contract's prefixes is refused with
the closest contract name (also under `RECORDING_`). Other variables (`ROS_*`, `RMW_*`,
`METROLLA_*`, ...) pass through.

Commands with the switch on: none, `run`, or the image's default command = run; `check` prints the
rendered file and the exec line; `check --json` the same as JSON (with `recording`: `null` live, or
the file, format, loop, stamps, state file and what the capture check `found`); `selfcheck` renders
every model against the vendor file, live and as a recording (run at image build); any other command
is refused.

## Recording playback (`RECORDING_FILE`, from v1.5.20-metrolla.2)

Contract mode only. With `RECORDING_FILE` the driver replays a pcap or pcapng capture of a RoboSense
sensor's UDP packets instead of listening to a sensor, publishing on the same topic, frame and
namespace, with the same point fields and QoS, as live (`SENSOR_ID`, `FRAME_ID`, `POINTCLOUD_TOPIC`
as above). Every other key the contract renders is the same as live for the same variables; only
`msg_source`, `use_lidar_clock`, `pcap_repeat`, `pcap_rate` and `pcap_path` differ
(`RECORDING_ONLY_KEYS`; `tests/unit/test_recording.py` renders both for every model and compares
them line by line). Legacy mode passes every `RECORDING_*` variable through untouched, as the
v1.5.18 entrypoint does with any variable it does not know
(`tests/legacy/cases/recording-vars-without-switch.env`).

```yaml
    volumes:
      - /var/lib/metrolla/recordings:/var/lib/metrolla/recordings:ro
      - <a writable host or tmpfs directory>:/run/metrolla/recording-state   # only with RECORDING_STATE_FILE
    environment:
      METROLLA_DRIVER_CONTRACT: "1"
      LIDAR_MODEL: rshelios
      SENSOR_ID: east
      DATA_PORT: "6699"                      # the port the sensor sent MSOP to in the capture
      DEVICE_PORT: "7788"                    # the port it sent DIFOP to in the capture
      RECORDING_FILE: /var/lib/metrolla/recordings/east.pcap
      RECORDING_FORMAT: pcap                 # or pcapng
      RECORDING_LOOP: "1"                    # default; 0 = play once, then stay up idle
      RECORDING_STAMPS: now                  # default; recorded = the packets' own time
      RECORDING_STATE_FILE: /run/metrolla/recording-state/east.json          # optional
    # network_mode: none works: the driver opens no socket for the sensor
```

How to record a capture that plays (on the host that receives the sensor, on the sensor's Ethernet
interface, both ports, whole packets):

```
tcpdump -s 0 -i <interface> -w east.pcap 'udp and (dst port 6699 or dst port 7788)'
```

What rs_driver does (1.5.20, `src/rs_driver/src/rs_driver/driver/input/input_pcap.hpp`, the
vendor's submodule, not changed; `tests/unit/test_recording.py` pins each point as text and
`tests/unit/test_recording_reader.py` runs the reader itself on test captures):

- **No sensor contact.** `msg_source: 3` makes the node create rs_driver's `InputPcap` in place of
  `InputSock`: no socket is opened (rs_driver never sends to the sensor in any mode). `SENSOR_IP` is
  optional and only written in the rendered file's header. The smoke tier runs the image with
  `--network none` and finds no UDP socket on 6699 or 7788.
- **Formats.** The file is opened with libpcap (`pcap_open_offline`), so classic pcap (microsecond
  or nanosecond, either byte order) and pcapng are read. `RECORDING_FORMAT` must say which the file
  is (`pcap` or `pcapng`); a mismatch is refused, naming the right value. No conversion is needed.
- **Which packets.** The reader keeps the records libpcap's filter `udp dst port <DATA_PORT>` or
  `udp dst port <DEVICE_PORT>` matches and copies the payload from a fixed offset of 42 bytes
  (Ethernet 14 + IPv4 20 + UDP 8), for the record's original length. What a payload is (MSOP,
  DIFOP) the driver decides by its first bytes (`55 aa`, `a5 ff`; `5a ff` with byte 5 for
  RS-AIRYLITE-ETH), not by its port. So `DATA_PORT` and `DEVICE_PORT` in recording mode are the
  ports the capture's packets went to.
- **No side file.** A mechanical model's calibration angles (and RS-EMX's pitch angles) come from
  the sensor's DIFOP packets, as live; they must be in the capture (the driver makes no cloud until
  the first one, `wait_for_difop`). The other solid-state models decode without DIFOP.
  `RECORDING_METADATA` is refused by name.
- **Pacing.** rs_driver never reads the records' timestamps. It sleeps at each frame boundary so
  that a frame takes `100 ms / pcap_rate`: at `pcap_rate: 1` it plays 10 frames a second whatever
  rate the sensor ran at (a 20 Hz capture would play at half speed). The node therefore (Metrolla
  code, `src/source/recording_probe.hpp`, only with `-p metrolla_recording:=true`) first decodes
  the start of the file once with rs_driver itself (its fastest rate, about 14 clouds, stamped with
  the packets' own clock), takes the median spacing of the clouds as the frame period, and plays
  with the `pcap_rate` that gives that period in whole milliseconds. It logs
  `rslidar-driver: recording: frame period 100.008 ms ... playing one frame every 100 ms`. The
  rendered `pcap_rate: 1.0` is the vendor's value, replaced by the node. When the period cannot be
  measured (fewer than four clouds in the file, or a spacing outside 10 ms to 1 s) the node says so
  and plays at the vendor's 10 frames a second. The reader's sleep overshoots a little, so a
  capture plays a few percent slow (TESTING.md has the numbers); the smoke tier requires the
  sensor's rate within 20%.
- **Stamps** (`RECORDING_STAMPS`; `TIME_MODE` is checked but decides nothing with a recording).
  `now`, the default, renders `use_lidar_clock: false`: each cloud is stamped with the host clock
  at the moment its first packet is decoded (less one packet's duration, as live with
  `TIME_MODE=host`). The reader paces the frames, so the stamps keep the capture's frame spacing,
  and they never go backwards, across the loop seam too (they go back only if the host clock is
  stepped back, as live). `recorded` renders `use_lidar_clock: true`: the packets' own time, i.e.
  the sensor's clock when the capture was made (not the capture file's record times); each loop
  goes back to the start. XYZI clouds carry no per-point time.
- **The first cloud.** rs_driver stamps the part-rotation it starts with `0` (its first-point time
  is set at the first frame boundary). This is the vendor's behaviour live as well (the live smoke
  check skips the first cloud for that reason); a recording does the same, once, at start.
- **End and loop.** With `pcap_repeat: true` the reader reopens the file at its end and reports
  `ERRCODE_PCAPREPEAT`; with `false` it reports `ERRCODE_PCAPEXIT` and its thread ends, and the
  node stays up (its main thread waits for a signal). With `metrolla_recording` the node
  (`src/source/source_driver.hpp`, `src/manager/recording_state.hpp`) counts a loop at each
  `ERRCODE_PCAPREPEAT` instead of logging the vendor's line per loop, and at `ERRCODE_PCAPEXIT`,
  once no cloud has come for 300 ms, logs once `recording ended (played once)`, writes the `ended`
  state and stays up publishing nothing; `docker stop` ends it with exit 0. The cloud in progress
  at the end of the file is not published (nothing ends it). In a loop the end of the file runs
  into its start: a capture that starts and ends inside a rotation gives two part-rotation clouds
  at each seam (the rotation the file ends in, up to its last packet, and the one it starts in),
  each taking a frame's time; every other cloud is a whole rotation.
- **Playback state** (`RECORDING_STATE_FILE`): `{"state": "playing"|"ended", "loops_done": N,
  "started_at": "<RFC 3339 UTC>", "ended_at": "<only when ended>"}`, the same file as the other
  Metrolla driver images write, written atomically (a temporary file in the same directory, fsync,
  rename): by the contract at start (`playing`, 0; it refuses to start when it cannot write there),
  by the node after each loop (at most once a second) and once at the end of a single play
  (`ended`, `loops_done` 1). Unset: nothing is written. `check` writes nothing.

The start-up check (`inspect_recording` in `docker/rslidar_env.py`, before the driver starts; also
run by `check`). It reads the header and at most the first 64 MiB of the file, then follows the
record headers alone to the end. Refused, one line naming the variable, exit 1:

| File | Why |
|---|---|
| missing, not a regular file, unreadable by the driver's uid, a link out of the directory | rs_driver would end with "Driver Initialize Error" (a restart loop) |
| not pcap or pcapng (compressed, text, a modified "Kuznetzov" pcap), shorter than a header | libpcap cannot open it, or this check cannot read it; `editcap -F pcap IN OUT` |
| a format that is not `RECORDING_FORMAT`'s | the variable is a check: set it to what the file is |
| link type other than 1 (Ethernet) on any interface of the file (`tcpdump -i any` writes Linux cooked capture, 113), also Ethernet with a frame check sequence | the reader's fixed 42-byte offset reads the payload from the wrong place and the driver drops every packet; a pcapng file with a second link type stops libpcap, which the reader takes for the end of the file |
| no UDP packet to `DATA_PORT` in the first 64 MiB (the ports it holds are named, most common first; where its MSOP packets go is named) | wrong `DATA_PORT`, or not this sensor's capture |
| packets to `DATA_PORT`, none of them MSOP | not the sensor's point data |
| no DIFOP packet to `DEVICE_PORT` for a model that needs DIFOP (where the capture's DIFOP packets go is named, or that it has none) | no cloud without the calibration angles |
| VLAN-tagged packets (802.1Q) | the reader's filter matches untagged frames only (the vendor's `use_vlan` is not rendered); `tcprewrite --enet-vlan=del` |
| packets to the two ports cut short by the snap length | the reader copies the original length, past what the file holds; record with `tcpdump -s 0` |
| IPv6, IPv4 options, IP fragments on the two ports | the fixed offset is wrong for them; fragments are not reassembled |
| MSOP packets to `DATA_PORT` from more than one sender | the driver cannot tell senders apart: two sensors would be decoded into one cloud |
| `LIDAR_MODEL=rsm1-jumbo` | rs_driver reads a jumbo-packet capture with another reader (`input_pcap_jumbo.hpp`: fragment reassembly, a sleep per packet) that is not checked or tested here |

Accepted and noted in `check --json`: other traffic beside the sensor's, a last record cut short
(a capture killed mid-write: libpcap stops there and the reader takes it for the end of the file,
so it loops or ends one record early; `cut_short_at`).

Refused by the node, exit 1, one line `rslidar-driver: refusing to start: RECORDING_FILE='...':
rs_driver decoded no point cloud from it as lidar_type ...`: a capture that passes the check above
but that the decoder makes no cloud of in the node's first pass, for example another model's
packets (`LIDAR_MODEL=rs16` with an RS-Helios capture).

Not built: VLAN-tagged captures (`use_vlan`), jumbo-packet captures (`rsm1-jumbo`), IMU packets
(the image is built without IMU parsing, as live).

## How it runs

`/ros_entrypoint.sh` execs `/opt/metrolla/rslidar/contract-entrypoint.sh`, which sources ROS 2
Jazzy and the workspace and execs `python3 -I /opt/metrolla/rslidar/rslidar_env.py`. That checks
the environment, writes `<RSLIDAR_RUN_DIR>/config.yaml` (the vendor's
`/ros2_ws/src/rslidar_sdk/config/config.yaml` with the contract's keys replaced; each must be there
exactly once or the image build fails) and execs
`/ros2_ws/install/rslidar_sdk/lib/rslidar_sdk/rslidar_sdk_node --ros-args [-r __ns:=/<SENSOR_ID>] -p config_path:=<file>`.
The node is PID 1 and ends cleanly on SIGTERM, exit 0 (one vendor line added, below). No launch
file runs (the vendor's `start.py` only starts the same node).

## For the product (metrolla-edge generator)

```yaml
image: ghcr.io/metrolla-inc/rslidar_drivers:<tag from main after this change, pinned by digest>
user: "97000:97000"
read_only: true
tmpfs: [/tmp]
network_mode: host
ipc: host
cap_drop: [ALL]
security_opt: ["no-new-privileges:true"]
environment:
  METROLLA_DRIVER_CONTRACT: "1"
  LIDAR_MODEL: rshelios           # metrolla-edge model "robosense-<model>" (prefix optional)
  SENSOR_IP: 192.168.1.200
  SENSOR_ID: <sensors[].id>
  DATA_PORT: "6699"               # MSOP; a second sensor on the host needs other ports...
  DEVICE_PORT: "7788"             # ...and its own DIFOP port (required when DATA_PORT != 6699)
  FRAME_ID: <frame>               # optional
  POINTCLOUD_TOPIC: <topic>       # optional
  TIME_MODE: host                 # or ptp/gps/sensor when the sensor is set to that time source
# no command, no config file mount
```

Same uid for every ROS container on the host: with host IPC, Fast DDS (the image's default RMW)
delivers between processes through shared memory, and a subscriber running as another uid gets
discovery but no data (seen in the Ouster smoke test; this smoke test runs its subscriber as the
driver's uid).

Host firewall: allow UDP `DATA_PORT` and `DEVICE_PORT` in from the sensor. The driver sends
nothing to the sensor.

Sensor side (not done by the driver): RoboSense ships sensors at 192.168.1.200 sending to
192.168.1.102, MSOP 6699, DIFOP 7788 (the vendor's documentation, rs_driver doc/howto; not checked
on a sensor). The destination address and both ports are set on the sensor's web page.

## Vendor code changes

For recording playback (v1.5.20-metrolla.2), in the fork's rslidar_sdk code only (rs_driver, the
vendor's submodule, is not changed), all behind the node parameter `metrolla_recording`, off by
default and set by the contract only with `RECORDING_FILE`: `node/rslidar_sdk_node.cpp` declares
`metrolla_recording` and `recording_state_file`; `src/source/source_driver.hpp` measures the frame
period before a pcap source starts, refuses a file the decoder makes no cloud of, and hands the
reader's two end-of-file messages to `src/manager/recording_state.hpp` (new, Metrolla's) in place
of the vendor's log line; `src/source/recording_probe.hpp` (new, Metrolla's) is the measuring pass.
Without the parameter (legacy mode, live, or the vendor's `msg_source: 3` set by hand) none of it
runs (`tests/unit/test_recording_play.py` plays the vendor path too). docs/VENDOR_DIFF.md lists it.

Before that, two commits of their own, both about stopping:

1. `rslidar_sdk_node` binds SIGTERM to the same handler as SIGINT. Before, rclcpp's SIGTERM handler
   shut ROS down but `main` kept waiting on a condition variable only that handler notifies, so
   `docker stop` waited 10 s and killed the node (exit 137).
2. With that alone the node crashed on every stop (exit 139 in the smoke test): rclcpp's handler
   shut ROS down from its own thread while the point cloud thread was still publishing, and
   `SourceDriver::stop()` joined its thread a second time from its destructor. Now rclcpp installs
   no signal handlers (`SignalHandlerOptions::None`), `main` stops the driver and its threads
   first and then shuts ROS down, the second join is skipped, and a signal that arrives before
   `main` starts waiting is no longer lost.

Both affect legacy mode too: `docker stop` (and Ctrl-C) of a legacy container now ends the node
cleanly instead of killing or crashing it.

## Not proven (needs hardware)

Certification needs a real RoboSense sensor. Proven only with synthetic packets (CI): rs_driver
1.5.20 decodes every model 1.5.18 knew exactly as 1.5.18 did (tests/regression), and the image
publishes RS-Helios and RS-LiDAR-M1 clouds that match an independent decoder point for point
(TESTING.md). Not proven: any real sensor's packets (firmware variants, dual return, real
calibration, FOV blind zones, jumbo packets), the three models new in 1.5.19/1.5.20 beyond a
synthetic decode, PTP/GPS time on a sensor (whether its clock is UTC or TAI), packet loss at real
rates on a busy unit, the factory network settings above. Recording playback: no real RoboSense
capture exists in the lab, so every recording test plays synthetic RS-Helios (10 and 20 Hz) and
RS-LiDAR-M1 packets written to pcap and pcapng by `docker/smoke/robosense_pcap.py`; a real
capture (real DIFOP content, dual return, other traffic on the link, hours of file) has not been
played.
