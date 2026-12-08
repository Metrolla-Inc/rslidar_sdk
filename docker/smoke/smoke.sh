#!/usr/bin/env bash
# Smoke tier of the RoboSense driver image (TESTING.md). Needs Docker and python3 (no sudo: the
# fake sensor sends UDP to 127.0.0.1 and the driver listens on all addresses).
# Usage: docker/smoke/smoke.sh IMAGE [OLD_IMAGE]
#
#   1. Image facts: entrypoint, command, user and workdir are the released v1.5.18 image's.
#   2. Legacy mode: no command, no contract: the image's own command decodes a fake RS-LiDAR-M1
#      (the model in the vendor config.yaml the legacy image reads) on /rslidar_points, frame
#      rslidar, sensor-clock stamps, every point checked. With OLD_IMAGE (the released
#      rslidar_drivers:v1.5.18) the same run is compared with it.
#   3. Contract checks and refusals in the image: byte-identical to tests/regression/golden/contract.
#   4. Contract runs as the product runs it (uid 97000, read-only root, tmpfs /tmp, cap-drop ALL,
#      no-new-privileges, host network and IPC, no command) against a fake RS-Helios: the node is
#      PID 1 and reads the rendered file; clouds on the contract's topic and frame, host or sensor
#      stamps, every point; docker stop ends it with exit 0 (three times, under load).
#   5. Recording playback (RECORDING_FILE): the fake sensor's RS-Helios packets written as pcap and
#      pcapng captures (robosense_pcap.py), the image run as the product runs it but with
#      --network none: PointCloud2 on the live topic with the live fields, every point, at the
#      capture's own rate (10 Hz, and 20 Hz for a 1200 rpm capture) across loops, stamps never
#      going backwards (RECORDING_STAMPS=now) or the packets' own time (recorded, from pcapng), no
#      socket on the sensor ports, the rendered file equal to check's, the state file counting
#      loops; a single play (RECORDING_LOOP=0) logs "recording ended (played once)" once, writes
#      "ended" and the container stays up; a capture the driver cannot read exits 1.
set -euo pipefail

IMAGE=${1:?usage: smoke.sh IMAGE [OLD_IMAGE]}
OLD_IMAGE=${2:-}
HERE=$(cd "$(dirname "$0")" && pwd)
REPO=$(cd "$HERE/../.." && pwd)
WORK=$(mktemp -d)
NAME=${SMOKE_NAME:-rslidar-smoke-$$}
FAKE=
FAILED=0
CLOCK_OFFSET=-100000.0  # the fake sensor's clock runs this far behind the host's
HARDENED=(--user 97000:97000 --read-only --tmpfs /tmp --cap-drop ALL
          --security-opt no-new-privileges:true --network host --ipc host)
SUMMARY=${GITHUB_STEP_SUMMARY:-/dev/null}

fail() { echo "SMOKE FAIL: $*" >&2; FAILED=1; }
ok() { echo "ok: $*"; }
expect() { local msg=$1; shift; if "$@"; then ok "$msg"; else fail "$msg"; fi; }
stop_fake() {
    if [[ -n "$FAKE" ]]; then
        kill -TERM "$FAKE" 2>/dev/null || true
        wait "$FAKE" 2>/dev/null || true
        FAKE=
    fi
}
cleanup() {
    stop_fake
    docker rm -f "$NAME" "$NAME-rec" >/dev/null 2>&1 || true
    rm -rf "$WORK"
}
trap cleanup EXIT

start_fake() {  # LABEL MODEL DATA_PORT DEVICE_PORT
    python3 "$HERE/fake_sensor.py" --model "$2" --data-port "$3" --device-port "$4" \
        --clock-offset "$CLOCK_OFFSET" --seconds 300 > "$WORK/$1.fake.log" 2>&1 &
    FAKE=$!
}

# check_cloud LABEL USER TOPIC FRAME MODEL STAMP: the cloud check, in the image, as USER.
# The checker runs as the driver's uid: with host IPC, Fast DDS delivers through shared memory,
# and a subscriber of another uid gets discovery but no data.
check_cloud() {
    local label=$1 user=$2 topic=$3 frame=$4 model=$5 stamp=$6
    set +e
    docker run --rm --network host --ipc host --user "$user" --read-only --tmpfs /tmp \
        -e ROS_HOME=/tmp/ros -e ROS_LOG_DIR=/tmp/ros/log ${CHECK_ENV:+-e "$CHECK_ENV"} \
        -v "$HERE:/smoke:ro" --entrypoint bash "$IMAGE" -c \
        "source /opt/ros/jazzy/setup.bash && exec python3 /smoke/check_cloud.py --topic '$topic' \
         --frame '$frame' --model '$model' --stamp '$stamp' --clock-offset '$CLOCK_OFFSET' \
         --clouds 5 --timeout 90" > "$WORK/$label.check.json" 2> "$WORK/$label.check.err"
    local code=$?
    set -e
    cat "$WORK/$label.check.json"
    if [[ $code -ne 0 ]]; then
        tail -20 "$WORK/$label.check.err" >&2
        show_logs "$label"
        return 1
    fi
}

show_logs() { echo "--- $1 log (tail)"; docker logs --tail 40 "$NAME" 2>&1 || true; }

# stop_exit: docker stop (SIGTERM, 10 s grace) and the container's exit code.
stop_exit() {
    local code
    docker stop -t 10 "$NAME" >/dev/null
    code=$(docker inspect -f '{{.State.ExitCode}}' "$NAME")
    if [[ "$code" != 0 ]]; then
        echo "--- exit $code; log (tail)" >&2
        docker logs --tail 30 "$NAME" >&2 2>&1 || true
    fi
    echo "$code"
}

# ---------------------------------------------------------------------------------------------
echo "== 1. image facts"
facts=$(docker image inspect -f '{{json .Config.Entrypoint}} {{json .Config.Cmd}} user={{.Config.User}} workdir={{.Config.WorkingDir}}' "$IMAGE")
echo "$facts"
expect "entrypoint, command, user and workdir as released" \
    test "$facts" = '["/ros_entrypoint.sh"] ["ros2","launch","rslidar_sdk","start.py"] user= workdir=/ros2_ws'
expect "the image's /ros_entrypoint.sh is this checkout's" \
    cmp -s <(docker run --rm --entrypoint cat "$IMAGE" /ros_entrypoint.sh) "$REPO/ros_entrypoint.sh"
expect "the image's vendor config is this checkout's config/config.yaml" \
    cmp -s <(docker run --rm --entrypoint cat "$IMAGE" /ros2_ws/src/rslidar_sdk/config/config.yaml) "$REPO/config/config.yaml"
expect "built with rs_driver 1.5.20" docker run --rm --entrypoint grep "$IMAGE" -q \
    "RSLIDAR_VERSION_PATCH 20" /ros2_ws/src/rslidar_sdk/src/rs_driver/src/rs_driver/macro/version.hpp
label=$(docker image inspect -f '{{index .Config.Labels "com.metrolla.driver.recording"}}' "$IMAGE")
expect "label com.metrolla.driver.recording names the formats it plays ($label)" test "$label" = "pcap,pcapng"

# ---------------------------------------------------------------------------------------------
echo "== 2. legacy mode (no contract): the image's command, vendor config (RSM1, 6699/7788)"
legacy_run() {  # LABEL IMAGE
    start_fake "$1" RSM1 6699 7788
    docker run -d --name "$NAME" --network host --ipc host \
        -e ROS_LOCALHOST_ONLY=1 -e USE_MACADDRESS_NS=0 "$2" >/dev/null
    local result=0
    CHECK_ENV=ROS_LOCALHOST_ONLY=1 check_cloud "$1" 0:0 /rslidar_points rslidar RSM1 sensor || result=1
    docker logs "$NAME" > "$WORK/$1.log" 2>&1 || true
    echo "$1: docker stop exit code $(stop_exit) (informational: legacy runs ros2 launch as PID 1)"
    docker rm -f "$NAME" >/dev/null
    stop_fake
    return $result
}
expect "legacy: /rslidar_points, frame rslidar, sensor-clock stamps, every point of every frame" \
    legacy_run legacy "$IMAGE"
expect "legacy: the node read the vendor config" grep -q "/ros2_ws/src/rslidar_sdk/config/config.yaml" "$WORK/legacy.log"
if [[ -n "$OLD_IMAGE" ]]; then
    expect "released image: same check" legacy_run released "$OLD_IMAGE"
    new=$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["data_sha256"])' "$WORK/legacy.check.json")
    old=$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["data_sha256"])' "$WORK/released.check.json")
    expect "legacy cloud data identical to the released image's ($old)" test "$new" = "$old"
    echo "Legacy clouds compared with $OLD_IMAGE: data sha256 $old (new $new)." >> "$SUMMARY"
fi

# ---------------------------------------------------------------------------------------------
echo "== 3. contract check and refusals in the image (goldens)"
# The recording cases read the synthetic captures the regression tier builds, mounted where the
# product mounts recordings.
python3 "$HERE/robosense_pcap.py" --fixtures "$WORK/fixtures"
for case in "$REPO"/tests/regression/cases/*.env; do
    stem=$(basename "$case" .env)
    switch=(-e METROLLA_DRIVER_CONTRACT=1)
    grep -q '^METROLLA_DRIVER_CONTRACT=' "$case" && switch=()
    for json in "" "--json"; do
        golden="$REPO/tests/regression/golden/contract/$stem${json:+.json}.golden"
        set +e
        # shellcheck disable=SC2086  # $json is empty or one word
        docker run --rm "${HARDENED[@]}" -v "$WORK/fixtures:/var/lib/metrolla/recordings:ro" \
            "${switch[@]}" --env-file "$case" "$IMAGE" check $json \
            > "$WORK/out" 2> "$WORK/err"
        code=$?
        set -e
        { echo "exit: $code"; echo "--- stdout"; cat "$WORK/out"; echo "--- stderr"; cat "$WORK/err"; } > "$WORK/got"
        if cmp -s "$WORK/got" "$golden"; then ok "check $stem ${json}"; else
            fail "check $stem ${json}: differs from its golden"; diff "$golden" "$WORK/got" | head -20 || true; fi
    done
done
set +e
docker run --rm "${HARDENED[@]}" -e METROLLA_DRIVER_CONTRACT=1 "$IMAGE" > "$WORK/out" 2>&1
code=$?
set -e
expect "contract with nothing set: exit 1, refusing to start" \
    bash -c "[[ $code -eq 1 ]] && grep -q 'rslidar-driver: refusing to start: LIDAR_MODEL is not set' '$WORK/out'"

# ---------------------------------------------------------------------------------------------
echo "== 4. contract runs (uid 97000, read-only, tmpfs /tmp, cap-drop ALL, host network and IPC)"
contract_start() {  # extra -e args...
    docker run -d --name "$NAME" "${HARDENED[@]}" -e METROLLA_DRIVER_CONTRACT=1 \
        -e LIDAR_MODEL=rshelios -e SENSOR_IP=127.0.0.1 "$@" "$IMAGE" >/dev/null
}

start_fake host RSHELIOS 6699 7788
contract_start -e SENSOR_ID=east -e FRAME_ID=east_lidar
expect "contract (host time): /east/rslidar_points, frame east_lidar, host stamps, every point" \
    check_cloud host 97000:97000 /east/rslidar_points east_lidar RSHELIOS host
pid1=$(docker exec "$NAME" cat /proc/1/cmdline | tr '\0' ' ')
echo "PID 1: $pid1"
expect "the node is PID 1 with the rendered config" \
    test "$pid1" = "/ros2_ws/install/rslidar_sdk/lib/rslidar_sdk/rslidar_sdk_node --ros-args -r __ns:=/east -p config_path:=/tmp/rslidar/config.yaml "
docker run --rm "${HARDENED[@]}" -e METROLLA_DRIVER_CONTRACT=1 -e LIDAR_MODEL=rshelios \
    -e SENSOR_IP=127.0.0.1 -e SENSOR_ID=east -e FRAME_ID=east_lidar "$IMAGE" check | sed '$d' > "$WORK/expected.yaml"
expect "the file the node read is what check renders" \
    cmp -s <(docker exec "$NAME" cat /tmp/rslidar/config.yaml) "$WORK/expected.yaml"
expect "running as uid 97000" test "$(docker exec "$NAME" id -u)" = 97000
mem=$(docker stats --no-stream --format '{{.MemUsage}}' "$NAME")
echo "Contract RS-Helios at 1500 packets/s: memory $mem" | tee -a "$SUMMARY"
code=$(stop_exit)
expect "docker stop under load: exit 0 (got $code)" test "$code" = 0
docker logs "$NAME" > "$WORK/host.log" 2>&1 || true
expect "the node logged its clean stop" grep -q "RoboSense-LiDAR-Driver is stopping" "$WORK/host.log"
docker rm -f "$NAME" >/dev/null
for i in 1 2; do
    contract_start -e SENSOR_ID=east
    sleep 8
    code=$(stop_exit)
    expect "repeat stop $i under load: exit 0 (got $code)" test "$code" = 0
    docker rm -f "$NAME" >/dev/null
done
stop_fake

start_fake sensor RSHELIOS 6700 7789
contract_start -e DATA_PORT=6700 -e DEVICE_PORT=7789 -e TIME_MODE=sensor -e POINTCLOUD_TOPIC=/lidar/points
expect "contract (sensor time, ports 6700/7789, absolute topic): /lidar/points, frame rslidar, sensor-clock stamps" \
    check_cloud sensor 97000:97000 /lidar/points rslidar RSHELIOS sensor
code=$(stop_exit)
expect "docker stop: exit 0 (got $code)" test "$code" = 0
docker rm -f "$NAME" >/dev/null
stop_fake

# ---------------------------------------------------------------------------------------------
echo "== 5. recording playback (RECORDING_FILE): synthetic RS-Helios captures, --network none"
REC="$WORK/rec"
STATE="$WORK/state"
mkdir -m 0755 "$REC"
mkdir -m 0777 "$STATE"  # the state directory the product mounts writable (the root is read-only)
# 3 s at 10 Hz, starting and ending inside a rotation at different angles, as a real capture does:
# 110 packets of the first rotation, 29 whole ones, 100 packets of the last.
python3 "$HERE/robosense_pcap.py" "$REC/helios.pcap" --frames 30.4 --start-packet 40
python3 "$HERE/robosense_pcap.py" "$REC/helios-once.pcap" --frames 10 --start-packet 40
python3 "$HERE/robosense_pcap.py" "$REC/helios.pcapng" --frames 20.4 --start-packet 40 --format pcapng
python3 "$HERE/robosense_pcap.py" "$REC/helios-20hz.pcap" --frames 60 --rpm 1200
python3 "$HERE/robosense_pcap.py" "$REC/helios-nodifop.pcap" --frames 2 --no-difop
RD=/var/lib/metrolla/recordings
SD=/run/metrolla/recording-state
# The product's restrictions, but no network at all: the driver must not need a sensor.
NONET=(--user 97000:97000 --read-only --tmpfs /tmp --cap-drop ALL --security-opt no-new-privileges:true
       --network none --ipc host -e ROS_LOCALHOST_ONLY=1 -v "$REC:$RD:ro")
REC_ENV=(-e METROLLA_DRIVER_CONTRACT=1 -e LIDAR_MODEL=rshelios -e SENSOR_ID=east -e FRAME_ID=east_lidar)

rec_start() {  # extra docker run args...
    docker run -d --name "$NAME-rec" "${NONET[@]}" -v "$STATE:$SD" "${REC_ENV[@]}" "$@" "$IMAGE" >/dev/null
}
rec_logs() { echo "--- $1 log (tail)"; docker logs --tail 60 "$NAME-rec" 2>&1 || true; }
# rec_check LABEL ARGS...: check_recording.py in the driver's network namespace (loopback only), as
# the driver's uid.
rec_check() {
    local label=$1; shift
    set +e
    docker run --rm --network "container:$NAME-rec" --ipc host --user 97000:97000 --read-only --tmpfs /tmp \
        --cap-drop ALL --security-opt no-new-privileges:true -e ROS_LOCALHOST_ONLY=1 -e ROS_HOME=/tmp/ros \
        -e ROS_LOG_DIR=/tmp/ros/log -v "$HERE:/smoke:ro" --entrypoint bash "$IMAGE" -c \
        'source /opt/ros/jazzy/setup.bash && exec python3 /smoke/check_recording.py "$@"' check \
        --topic /east/rslidar_points --frame east_lidar "$@" \
        > "$WORK/$label.check.json" 2> "$WORK/$label.check.err"
    local code=$?
    set -e
    python3 - "$WORK/$label.check.json" <<'PY' || true
import json, sys
d = json.load(open(sys.argv[1]))
print({k: d.get(k) for k in ("received", "clouds", "cloud_sizes", "rate_hz", "stamp_steps_s", "stamp_lag_s",
                             "stamps_going_back", "max_error_m", "problems")})
PY
    if [[ $code -ne 0 ]]; then
        tail -20 "$WORK/$label.check.err" >&2
        rec_logs "$label"
        return 1
    fi
}
rec_stop() {  # the container's exit code after docker stop, then remove it
    local code
    docker stop -t 10 "$NAME-rec" >/dev/null || true
    code=$(docker inspect -f '{{.State.ExitCode}}' "$NAME-rec")
    docker rm -f "$NAME-rec" >/dev/null 2>&1 || true
    echo "$code"
}

# 5a. A loop (RECORDING_LOOP and RECORDING_STAMPS at their defaults: 1, now). 45 clouds from a file
# that holds 31: played more than once, at 10 Hz, whole rotations and the file's two ends.
LOOP_ENV=(-e "RECORDING_FILE=$RD/helios.pcap" -e RECORDING_FORMAT=pcap -e "RECORDING_STATE_FILE=$SD/east.json")
rec_start "${LOOP_ENV[@]}"
expect "loop: 45 PointCloud2 on /east/rslidar_points from a 3 s pcap, --network none, 10 Hz, host stamps never going back, every point" \
    rec_check loop --clouds 45 --rate 10 --stamps now --start-packet 40 --tail-packets 100
pid1=$(docker exec "$NAME-rec" cat /proc/1/cmdline | tr '\0' ' ' || true)
echo "PID 1: $pid1"
expect "the node is PID 1, told it plays a recording" \
    test "$pid1" = "/ros2_ws/install/rslidar_sdk/lib/rslidar_sdk/rslidar_sdk_node --ros-args -r __ns:=/east -p config_path:=/tmp/rslidar/config.yaml -p metrolla_recording:=true -p recording_state_file:=$SD/east.json "
docker run --rm "${NONET[@]}" "${REC_ENV[@]}" "${LOOP_ENV[@]}" "$IMAGE" check | sed '$d' > "$WORK/rec-expected.yaml"
expect "the file the node read is what check renders" \
    cmp -s <(docker exec "$NAME-rec" cat /tmp/rslidar/config.yaml) "$WORK/rec-expected.yaml"
expect "the render reads the file in a loop (msg_source 3, pcap_repeat true)" \
    bash -c "grep -q '^  msg_source: 3 ' '$WORK/rec-expected.yaml' && grep -q '^      pcap_repeat: true ' '$WORK/rec-expected.yaml' && grep -q '^      pcap_path: \"$RD/helios.pcap\"' '$WORK/rec-expected.yaml'"
# No socket on the sensor's ports (UDP 6699 = 0x1A2B, 7788 = 0x1E6C) in the driver's namespace.
docker exec "$NAME-rec" sh -c 'cat /proc/net/udp && { cat /proc/net/udp6 2>/dev/null || true; }' > "$WORK/rec-sockets.txt" \
    || fail "cannot read the driver's socket tables (not running?)"
expect "no UDP socket on port 6699 or 7788 in the driver's namespace" \
    bash -c "! awk '{print \$2}' '$WORK/rec-sockets.txt' | grep -Eiq ':(1A2B|1E6C)\$'"
cat "$STATE/east.json" || true
expect "the state file says playing, at least one loop done" python3 -c '
import json, sys
d = json.load(open(sys.argv[1]))
assert d["state"] == "playing" and d["loops_done"] >= 1 and d["started_at"].endswith("Z") and "ended_at" not in d, d
' "$STATE/east.json"
docker logs "$NAME-rec" > "$WORK/rec-loop.log" 2>&1 || true
grep -E "^rslidar-driver:" "$WORK/rec-loop.log" || true
expect "the start line names the recording and no sensor" \
    grep -q "^rslidar-driver: RoboSense RS-Helios recording $RD/helios.pcap (pcap, loop, stamps now), data port 6699, device port 7788, topic /east/rslidar_points, frame east_lidar, config /tmp/rslidar/config.yaml, no sensor contacted$" "$WORK/rec-loop.log"
expect "the node measured the capture's 10 Hz and plays one frame every 100 ms" \
    grep -q "^rslidar-driver: recording: frame period 100\.0[0-9]* ms by the packets' own clock .*: playing one frame every 100 ms " "$WORK/rec-loop.log"
expect "no log line per loop" bash -c "! grep -q 'Info_PcapRepeat' '$WORK/rec-loop.log'"
code=$(rec_stop)
expect "docker stop while playing: exit 0 (got $code)" test "$code" = 0

# 5b. pcapng, and the packets' own time (RECORDING_STAMPS=recorded): 30 clouds from a file that
# holds 21; the stamps stay inside the capture's 2 s and go back at each loop.
rec_start -e "RECORDING_FILE=$RD/helios.pcapng" -e RECORDING_FORMAT=pcapng -e RECORDING_STAMPS=recorded
expect "pcapng, recorded stamps: 30 clouds, 10 Hz, every point, the packets' own time" \
    rec_check pcapng --clouds 30 --rate 10 --stamps recorded --t0 1700000000 --span 2.05 \
    --start-packet 40 --tail-packets 100
expect "no state file without RECORDING_STATE_FILE" test "$(find "$STATE" -type f | wc -l | tr -d ' ')" = 1
code=$(rec_stop)
expect "docker stop: exit 0 (got $code)" test "$code" = 0

# 5c. A capture of a sensor at 20 Hz (1200 rpm) plays at 20 Hz: rs_driver alone would play 10 frames
# a second; the node measures the frame period from the packets' own clock.
rec_start -e "RECORDING_FILE=$RD/helios-20hz.pcap" -e RECORDING_FORMAT=pcap
expect "a 20 Hz capture: 80 clouds at 20 Hz, host stamps never going back" \
    rec_check fast --clouds 80 --rate 20 --stamps now --rpm 1200
docker logs "$NAME-rec" > "$WORK/rec-fast.log" 2>&1 || true
expect "the node measured 50 ms a frame" grep -q "playing one frame every 50 ms " "$WORK/rec-fast.log"
code=$(rec_stop)
expect "docker stop: exit 0 (got $code)" test "$code" = 0

# 5d. RECORDING_LOOP=0: the 1 s file is played once; the node logs one line, writes "ended" and
# stays up (a restart policy must not replay it).
rec_start -e "RECORDING_FILE=$RD/helios-once.pcap" -e RECORDING_FORMAT=pcap -e RECORDING_LOOP=0 \
    -e "RECORDING_STATE_FILE=$SD/once.json"
for _ in $(seq 1 60); do
    grep -qs '"ended"' "$STATE/once.json" && break
    sleep 1
done
sleep 5
docker logs "$NAME-rec" > "$WORK/rec-once.log" 2>&1 || true
cat "$STATE/once.json" || true
expect "RECORDING_LOOP=0: the log says 'recording ended (played once)' exactly once" \
    test "$(grep -cx 'recording ended (played once)' "$WORK/rec-once.log")" = 1
expect "RECORDING_LOOP=0: the state file says ended, 1 play" python3 -c '
import json, sys
d = json.load(open(sys.argv[1]))
assert d["state"] == "ended" and d["loops_done"] == 1 and d["started_at"].endswith("Z") and d["ended_at"].endswith("Z"), d
' "$STATE/once.json"
expect "RECORDING_LOOP=0: the container is still running after the end" \
    test "$(docker inspect -f '{{.State.Running}}' "$NAME-rec")" = true
code=$(rec_stop)
expect "RECORDING_LOOP=0: docker stop after the end: exit 0 (got $code)" test "$code" = 0

# 5e. A file the driver cannot read is refused with exit 1 and one line, by the contract (the
# capture check) or, where only the decoder can tell, by the node before it publishes.
refused_run() {  # LABEL docker-run-args...: exit code in $code, stderr in $WORK/LABEL.err
    local label=$1; shift
    set +e
    docker run --rm "${NONET[@]}" "$@" "$IMAGE" > "$WORK/$label.out" 2> "$WORK/$label.err"
    code=$?
    set -e
    grep "refusing to start" "$WORK/$label.err" || tail -5 "$WORK/$label.err"
}
refused_run nodifop "${REC_ENV[@]}" -e "RECORDING_FILE=$RD/helios-nodifop.pcap" -e RECORDING_FORMAT=pcap
expect "a capture without DIFOP packets is refused, exit 1 ($code)" test "$code" = 1
expect "the refusal is one line naming RECORDING_FILE and how to record both ports" \
    bash -c "test \$(wc -l < '$WORK/nodifop.err') = 1 && grep -q \"^rslidar-driver: refusing to start: RECORDING_FILE='$RD/helios-nodifop.pcap' has MSOP packets to DATA_PORT 6699 but no DIFOP packet.*tcpdump -s 0\" '$WORK/nodifop.err'"
refused_run format "${REC_ENV[@]}" -e "RECORDING_FILE=$RD/helios.pcapng" -e RECORDING_FORMAT=pcap
expect "RECORDING_FORMAT that is not the file's is refused, exit 1 ($code)" \
    bash -c "test $code = 1 && grep -q '^rslidar-driver: refusing to start: RECORDING_FORMAT=pcap but RECORDING_FILE=.* is a pcapng file' '$WORK/format.err'"
refused_run model -e METROLLA_DRIVER_CONTRACT=1 -e LIDAR_MODEL=rs16 -e "RECORDING_FILE=$RD/helios-once.pcap" \
    -e RECORDING_FORMAT=pcap
expect "another model's capture: the node refuses before it publishes, exit 1 ($code)" test "$code" = 1
expect "the node's refusal names RECORDING_FILE and the model" \
    grep -q "^rslidar-driver: refusing to start: RECORDING_FILE='$RD/helios-once.pcap': rs_driver decoded no point cloud from it as lidar_type RS16 " "$WORK/model.err"
refused_run state "${REC_ENV[@]}" -e "RECORDING_FILE=$RD/helios-once.pcap" -e RECORDING_FORMAT=pcap \
    -e "RECORDING_STATE_FILE=$SD/east.json"
expect "RECORDING_STATE_FILE with no writable directory mounted is refused, exit 1 ($code)" \
    bash -c "test $code = 1 && grep -q \"^rslidar-driver: refusing to start: RECORDING_STATE_FILE='$SD/east.json' cannot be written\" '$WORK/state.err'"

if [[ $FAILED -ne 0 ]]; then
    for log in rec-loop rec-fast rec-once; do
        if [[ -f "$WORK/$log.log" ]]; then echo "== $log log (tail)"; tail -40 "$WORK/$log.log"; fi
    done
    echo "SMOKE: FAILED" >&2
    exit 1
fi
echo "SMOKE: all checks passed"
