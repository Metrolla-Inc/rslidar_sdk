# Tests (Metrolla)

Three tiers, separately named jobs in `.github/workflows/ci.yml`. The vendor's own tests
(`src/rs_driver/test`, gtest) are not run by the Metrolla image build (as in v1.5.18).
`.github/workflows/vendor-watch-tests.yml` tests the weekly vendor comparison separately.

| Tier | Command | What it proves |
|---|---|---|
| unit | `python -m pytest tests/unit tests/legacy` (+ shellcheck, hadolint in CI; needs g++, and libpcap-dev and libyaml-cpp-dev for the recording tests) | the contract (docker/rslidar_env.py): every variable, default, refusal, model name, the rendered config against the vendor's `config/config.yaml`, the exec line, the run/check/selfcheck commands; the legacy entrypoint is v1.5.18's plus the opt-in block; the smoke test's synthetic RS-Helios and M1 packets decode in rs_driver (built from the submodule) to exactly the reference points the smoke test expects; recording playback (below) |
| regression | `RS_DRIVER_OLD=<rs_driver 1.5.18 tree> python -m pytest tests/regression tests/legacy` | goldens: legacy entrypoint records for 7 environments, generated from the v1.5.18 entrypoint (`tests/legacy/ros_entrypoint-v1.5.18.sh`, git blob pinned); contract `check` and `check --json` output for 18 environments (accepted and refused); decoding of every model rs_driver 1.5.18 knew (18 models x 2 seeds x 2 distance settings, 1500 packets each, through rs_driver's LidarDriver) identical to 1.5.18, except the differences listed in docs/VENDOR_DIFF.md; with `RS_DRIVER_OLD` also that the 1.5.18 source still gives those goldens; past bugs (SIGTERM did not end the node; images pushed for branches, unpinned actions; Dockerfile cloned rs_driver's moving branch and rslidar_msg unpinned), each failing on the released v1.5.18 files; recording playback: 21 more contract environments (5 accepted, 16 refused) read against the synthetic captures, `RECORDING_*` untouched in legacy mode, no refused recording ever reaches the node, the node paces a recording itself (each failing on v1.5.20-metrolla.1) |
| smoke | `docker/smoke/smoke.sh IMAGE [OLD_IMAGE]` (needs Docker and python3) | the real image: entrypoint/command/user/workdir unchanged, rs_driver 1.5.20 inside; legacy mode (no contract, the image's command and baked-in config, RSM1) publishes `/rslidar_points` frame `rslidar` from a fake M1 at 6300 packets/s, sensor-clock stamps, every point of five frames; with OLD_IMAGE the released image gives the same cloud data; contract `check` and refusals byte-identical to the goldens; contract as uid 97000, read-only root, tmpfs /tmp, cap-drop ALL, no-new-privileges, host network and IPC, from a fake RS-Helios at 1500 packets/s: PID 1 is the node reading the rendered file, clouds on the contract topic and frame, host stamps (and sensor stamps with TIME_MODE=sensor on ports 6700/7789), every point of five frames, three `docker stop` under load with exit 0; recording playback from synthetic captures with `--network none` (below) |

## Recording playback (`RECORDING_FILE`)

No real RoboSense capture exists in the lab (8 Dec 2026): every test below plays **synthetic**
packets, the fake sensor's RS-Helios (600 rpm = 10 Hz, and 1200 rpm = 20 Hz) and RS-LiDAR-M1,
written to classic pcap and pcapng by `docker/smoke/robosense_pcap.py` (standard library). No
capture is stored in the repository or the image; the tests build them.

| Tier | File | What it proves |
|---|---|---|
| unit | `tests/unit/test_recording.py` | every `RECORDING_*` variable, value and combination and each refusal; the render; **parity**: for every model and six environments the live and the recording render are equal line by line except `msg_source`, `use_lidar_clock`, `pcap_repeat`, `pcap_rate`, `pcap_path`, with the same topic, frame, namespace and node command; the capture check on captures built in the test: accepted (pcap little/big-endian, micro/nanosecond; pcapng little/big-endian, enhanced, simple and obsolete packet blocks; other traffic; a last record cut short) and refused (missing, directory, unreadable, a link out, not a capture, short header, modified pcap, format mismatch, seven link types, a second pcapng link type also past the scanned part, no interface, no packet to the port with the ports named, not MSOP, no DIFOP where the decoder needs it for each model, VLAN, snap length, IPv6, IPv4 options, fragments, two senders); the scan bound; `run` never execs the node on a refused file; the first state file; the facts of rs_driver's reader the check relies on, pinned as text |
| unit | `tests/unit/test_recording_reader.py` | rs_driver's own reader and decoder (built from the submodule with libpcap, no ROS) on the same captures: classic pcap in all four variants and pcapng in both byte orders are read; the frame period is measured (100 ms, and 50 ms for the 20 Hz capture); M1 decodes without DIFOP; and the reader makes **no cloud** of what the check refuses: no DIFOP, another model, Linux cooked capture, a VLAN tag, IPv6, IPv4 options |
| unit | `tests/unit/test_recording_play.py` | the node's own source (`SourceDriver`, built with yaml-cpp and libpcap, no ROS) playing the file the contract renders: 10 clouds a second from a 10 Hz capture and 20 from a 20 Hz one (within 20%), across loops, host stamps never going backwards, whole rotations organised as live plus the two part-rotations at each seam; `recorded` stamps inside the capture and going back at each loop; a single play ends once, logs the line once, writes `ended` with one play and the process stays up; pcapng plays; another model's capture ends with exit 1 and one line; and without the node parameter the vendor path plays 10 frames a second with its own log lines |
| unit | `tests/unit/test_recording_state.py` | the state writer (C++): one write per loop at most once a second, `ended` once after the last cloud, atomic, mode 0644, an unwritable directory reported once; where the vendor code calls it |
| regression | `tests/regression/cases/*recording*.env`, `test_past_bugs.py` 6-8 | goldens of `check` and `check --json` for the recording environments; the three past-bug checks |
| smoke | `docker/smoke/smoke.sh` section 5 | the built image as uid 97000, read-only root, tmpfs /tmp, cap-drop ALL, `--network none`: 45 PointCloud2 on the live topic and frame from a 3 s pcap (31 clouds a play) at 10 Hz within 20%, the live fields, every point of a whole rotation against the reference decoder and every part-rotation a slice of it, host stamps never going backwards; PID 1 is the node; the rendered file equals `check`'s; no UDP socket on 6699/7788; the state file counts loops; pcapng with `RECORDING_STAMPS=recorded` (stamps inside the capture, going back at the loop); a 20 Hz capture at 20 Hz; `RECORDING_LOOP=0` logs `recording ended (played once)` once, writes `ended`, and the container is still running; four refusals exit 1 (no DIFOP, format mismatch, another model's capture refused by the node, no writable state directory); `docker stop` exits 0 each time; section 3 also runs the recording goldens in the image |

Rates measured (synthetic RS-Helios, `tests/unit/test_recording_play.py`, 8 Dec 2026, a laptop):
9.7 clouds a second for the 10 Hz capture (the reader sleeps 100 ms a frame and oversleeps by 1 to
4 ms), 19 to 20 for the 20 Hz one. The CI smoke job prints `rate_hz` for each run.

The reader tests need Linux (rs_driver's socket input does not build elsewhere); on another system
`RSLIDAR_TEST_CXXFLAGS` adds compiler flags (a force-included header that declares what is
missing), and without it they skip. In CI (`CI` set) a skip is a failure.

A real capture, when one exists (a manual bench step; captures never go into the repository or an
image): record on the receiving host with
`tcpdump -s 0 -i <interface> -w east.pcap 'udp and (dst port 6699 or dst port 7788)'`, then

```
docker run --rm --network none --user 97000:97000 --read-only --tmpfs /tmp \
  -v /path/to/captures:/var/lib/metrolla/recordings:ro \
  -e METROLLA_DRIVER_CONTRACT=1 -e LIDAR_MODEL=<model> -e SENSOR_ID=east \
  -e RECORDING_FILE=/var/lib/metrolla/recordings/east.pcap -e RECORDING_FORMAT=pcap IMAGE check --json
```

(what the capture check found), then the same without `check --json` and, in the driver's network
namespace, `ros2 topic hz /east/rslidar_points` and `ros2 topic echo --once --field header`: note
clouds a second, points a cloud, the stamps, and the node's `frame period` line.

Run the Python tiers locally: `python -m venv .venv && .venv/bin/pip install pytest==9.0.1
pyyaml==6.0.3`, check out the submodule, then the commands above. For `RS_DRIVER_OLD`:
`git -C src/rs_driver archive cd358851ab65bf57fc7e321837be2a425305b298 | tar -x -C /tmp/rs_driver-1.5.18`.
`REGEN=1` rewrites goldens (legacy ones only from the v1.5.18 script; decode ones only for the
current rs_driver's listed differences and new models, never 1.5.18's).

Not covered here (needs hardware): see docs/METROLLA_DRIVER_CONTRACT.md, "Not proven".

Image tags (owner, 22 Nov 2026): `v<vendor version>-metrolla.<n>`, never a vendor's own tag (the
first after rs_driver 1.5.20 would be `v1.5.20-metrolla.1`). The image workflow refuses any other
`v*` tag and never overwrites an existing image tag; `tests/regression/test_past_bugs.py` runs its
tag step on good and bad names.
