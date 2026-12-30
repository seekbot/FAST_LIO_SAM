#!/bin/bash
# Replays an adapted bag through the ROS 2 node with a readiness start, then checks the run.
# Run inside the Kilted container, workspace sourced, from the checkout the node was built from.
# Usage: tools/replay_ros2.sh BAG RUN_DIR
#   exit 0 = nominal; 1 = startup or run failure (reason in RUN_DIR/result.txt);
#   2 = tool or input error (usage, unusable bag, RUN_DIR exists, save directory not usable)
# CPU affinity is set outside, e.g. docker run --cpuset-cpus=0-15 (P-cores of the i9-13950HX).

NODE_START_TIMEOUT_S=60   # [s] launch until /save_pose is advertised
READY_TIMEOUT_S=60        # [s] readiness gate
PLAY_MARGIN_S=30          # [s] added to the bag's playback time
OUTPUT_TIMEOUT_S=30       # [s] player exit until mat_pre.txt has every expected line
LOOP_QUIET_S=3            # [s] loop counts unchanged this long = loop work done
LOOP_TIMEOUT_S=60         # [s] bound on that wait
CALL_TIMEOUT_S=30         # [s] each ros2 CLI call to the node (U9)
STOP_TIMEOUT_S=30         # [s] recorder and node stop
TOPICS="/Odometry /path /fast_lio_sam/path_update /fast_lio_sam/mapping/loop_closure_constraints"
SAVED="optimized_pose.txt without_optimized_pose.txt transformations.pcd GlobalMap.pcd"
TOOLS=$(cd "$(dirname "$0")" && pwd)
LOG_DIR=$TOOLS/../FAST_LIO_SAM/Log    # the node's ROOT_DIR/Log (mat_pre.txt)
SAVE_DIR=$HOME/out                    # $HOME + savePCDDirectory of config/husky_sim.yaml
RUN="" FAILURE="" ZEN="" LAUNCH="" NODE="" REC="" PLAY=""

stage() { echo "$1 $(date +%s.%N)" >> "$RUN/stage.txt"; }

die() {   # tool or input error: one line, exit 2
    echo "replay_ros2: $1" >&2
    [ -n "$RUN" ] && echo "tool_error $1" > "$RUN/result.txt"
    exit 2
}

fail() {  # startup or run failure: keep the first reason, carry on to shutdown
    [ -z "$FAILURE" ] && FAILURE=$1
    stage "failure $1"
}

writable() { touch "$SAVE_DIR/.write_probe" 2>/dev/null && rm -f "$SAVE_DIR/.write_probe"; }

alive() { [ -n "$1" ] && kill -0 "$1" 2>/dev/null; }

any_alive() { for p in "$@"; do alive "$p" && return 0; done; return 1; }

cleanup() {   # stop what this script started and is still running, by PID, bounded
    local p
    for p in $PLAY $REC ${NODE:-$LAUNCH}; do alive "$p" && kill -INT "$p"; done
    for _ in $(seq "$STOP_TIMEOUT_S"); do
        any_alive $PLAY $REC $NODE $LAUNCH || break
        sleep 1
    done
    for p in $PLAY $REC $NODE $LAUNCH $ZEN; do alive "$p" && kill -KILL "$p"; done
}
trap cleanup EXIT
trap 'die "interrupted"' INT TERM

# Preconditions: nothing is started unless all hold.
[ $# -eq 2 ] || die "usage: tools/replay_ros2.sh BAG RUN_DIR"
BAG=$(realpath -q "$1") && [ -d "$BAG" ] || die "no bag folder at $1"
[ -e "$2" ] && die "$2 exists; every run needs a new folder"
mkdir -p "$2" && RUN=$(cd "$2" && pwd) || die "cannot create $2"
N=$(python3 -c "import sys; sys.path.insert(0, sys.argv[1]); import start_check_ros2 as s
print(len(s.expected_stamps(sys.argv[2])))" "$TOOLS" "$BAG") || die "unusable bag $BAG"
PLAY_S=$(python3 -c "import sys, rosbag2_py
print(rosbag2_py.Info().read_metadata(sys.argv[1], '').duration.nanoseconds // 10**9 + 1)" \
    "$BAG") || die "cannot read the duration of $BAG"
[ -z "$(ls -A "$SAVE_DIR" 2>/dev/null)" ] || die "$SAVE_DIR is not empty (files of another run?)"
mkdir -p "$SAVE_DIR" && writable || die "$SAVE_DIR is not writable (U9)"
[ -d "$LOG_DIR" ] || die "no $LOG_DIR; run the tool from the checkout the node was built from"
BIN=$(ros2 pkg prefix fast_lio_sam 2>/dev/null)/lib/fast_lio_sam/fastlio_sam_mapping
[ -x "$BIN" ] || die "fast_lio_sam is not built or the workspace is not sourced"

# Records of the run's conditions.
sha256sum "$BIN" "${BIN%/*/*}"/lib{fast_lio_sam_ros,ikd_Tree}.so > "$RUN/binary_sha256.txt" \
    || die "cannot record the checksums of the node and its libraries"
grep Cpus_allowed_list /proc/self/status > "$RUN/cpus_allowed.txt"
env | grep -E '^(RMW_|ROS_|OMP_|GOMP_|LD_PRELOAD)' | sort > "$RUN/env.txt"
echo "bag $BAG expected_outputs $N playback_s $PLAY_S" > "$RUN/inputs.txt"
cd "$RUN" || die "cannot enter $RUN"
stage start

# Router and node; the node truncates mat_pre.txt before it advertises /save_pose.
ros2 run rmw_zenoh_cpp rmw_zenohd > zenohd.log 2>&1 & ZEN=$!
sleep 2
stdbuf -oL -eL ros2 launch fast_lio_sam mapping_husky_sim.launch.xml > launch.log 2>&1 & LAUNCH=$!
deadline=$((SECONDS + NODE_START_TIMEOUT_S))
until timeout "$CALL_TIMEOUT_S" ros2 service list 2>/dev/null | grep -qx /save_pose; do
    if ! alive "$LAUNCH" || [ $SECONDS -ge $deadline ]; then
        fail "node_start: /save_pose not advertised within ${NODE_START_TIMEOUT_S} s"
        break
    fi
    sleep 1
done
NODE=$(pgrep -P "$LAUNCH" -f "^$BIN")   # the node of this launch, not another instance
[ -z "$FAILURE" ] && [ "$(echo $NODE | wc -w)" != 1 ] \
    && fail "node_start: not exactly one node process under this launch ($NODE)"
if [ -z "$FAILURE" ]; then
    stage "node_up pid $NODE"
    [ -f "$LOG_DIR/mat_pre.txt" ] && [ ! -s "$LOG_DIR/mat_pre.txt" ] \
        || die "$LOG_DIR/mat_pre.txt not freshly created: the node writes elsewhere"
    timeout "$CALL_TIMEOUT_S" ros2 node info /laserMapping > node_info.txt 2>&1
    timeout "$CALL_TIMEOUT_S" ros2 param dump /laserMapping > params.yaml 2>&1

    # Recorder, paused player, readiness gate (exit 2 of the gate is a tool error).
    ros2 bag record -s mcap -o outputs $TOPICS > record.log 2>&1 & REC=$!
    ros2 bag play --clock 100 --start-paused "$BAG" > play.log 2>&1 & PLAY=$!
    python3 "$TOOLS/replay_ready_ros2.py" readiness.json "$READY_TIMEOUT_S" > readiness.log 2>&1
    case $? in
        0) stage resumed ;;
        2) die "readiness gate refused its arguments (readiness.log)" ;;
        *) fail "startup: readiness gate (readiness.log)"; kill -INT "$PLAY" ;;
    esac
fi

# Completion, bounded at every step; the first failure is kept, shutdown always follows.
lines() { wc -l < "$LOG_DIR/mat_pre.txt"; }

wait_played() {   # the player exits by itself while the node stays up
    local deadline=$((SECONDS + PLAY_S + PLAY_MARGIN_S))
    while alive "$PLAY"; do
        alive "$NODE" || { fail "run: node exited during playback"; return; }
        [ $SECONDS -lt $deadline ] || { fail "run: playback not finished in time"; return; }
        sleep 1
    done
    wait "$PLAY"
    local status=$?
    PLAY=""  # reaped: its PID may now belong to another process
    [ "$status" -eq 0 ] || { fail "run: player exited with status $status (play.log)"; return; }
    stage played
}

wait_outputs() {  # mat_pre.txt (flushed per line) reaches exactly N lines
    local deadline=$((SECONDS + OUTPUT_TIMEOUT_S)) n
    while n=$(lines); [ "$n" -lt "$N" ]; do
        alive "$NODE" || { fail "run: node exited at $n of $N outputs"; return; }
        [ $SECONDS -lt $deadline ] || { fail "run: $n of $N outputs in time"; return; }
        sleep 1
    done
    [ "$n" -eq "$N" ] || { fail "run: $n outputs, more than the $N expected"; return; }
    stage "outputs $n"
}

wait_loops_quiet() {  # no new accepted loop or graph update for more than LOOP_QUIET_S
    local deadline=$((SECONDS + LOOP_TIMEOUT_S)) last=-1 since=$SECONDS count
    while [ $((SECONDS - since)) -le $LOOP_QUIET_S ]; do
        alive "$NODE" || { fail "run: node exited during loop work"; return; }
        [ $SECONDS -lt $deadline ] || { fail "run: loop work not quiet in time"; return; }
        count=$(grep -cE 'loopNoiseQueue|IS(MA|AM)2 Update' launch.log)
        [ "$count" != "$last" ] && last=$count since=$SECONDS
        sleep 1
    done
    stage "loops_quiet accepted $(grep -c loopNoiseQueue launch.log)"
}

save() {  # U9: directory re-checked, each call bounded, every file present
    local f
    writable || { fail "save: $SAVE_DIR not writable (U9)"; return; }
    timeout "$CALL_TIMEOUT_S" ros2 service call /save_pose fast_lio_sam/srv/SavePose \
        "{resolution: 0.0, destination: ''}" > services.log 2>&1 \
        || { fail "save: /save_pose not answered"; return; }
    timeout "$CALL_TIMEOUT_S" ros2 service call /save_map fast_lio_sam/srv/SaveMap \
        "{resolution: 0.0, destination: ''}" >> services.log 2>&1 \
        || { fail "save: /save_map not answered"; return; }
    for f in $SAVED; do
        [ -s "$SAVE_DIR/$f" ] || { fail "save: $f missing or empty"; return; }
    done
    stage saved
}

stop() {  # SIGINT, wait STOP_TIMEOUT_S, else SIGKILL as a failure
    alive "$1" || return 0
    kill -INT "$1"
    for _ in $(seq "$STOP_TIMEOUT_S"); do alive "$1" || return 0; sleep 1; done
    kill -KILL "$1"
    fail "shutdown: $2 still running ${STOP_TIMEOUT_S} s after SIGINT (killed)"
}

shutdown() {  # player (only after a failure), recorder (finalises its bag), node, router
    stop "$PLAY" player
    stop "$REC" recorder
    stop "${NODE:-$LAUNCH}" node
    for _ in $(seq "$STOP_TIMEOUT_S"); do alive "$LAUNCH" || break; sleep 1; done
    [ -z "$NODE" ] || grep -q "process has finished cleanly" launch.log \
        || fail "shutdown: node did not finish cleanly (launch.log)"
    alive "$ZEN" && kill "$ZEN"
    stage stopped
}

count() { awk -v t="$1" '$1 == t {print $2}' recorded_counts.txt; }

verify() {  # outputs copied for the record, recorded bag, start check
    local f
    mkdir -p Log out && cp "$LOG_DIR"/*.txt Log/ && cp -r "$SAVE_DIR"/. out/ \
        || fail "verify: copying the node's files into $RUN failed"
    for f in $SAVED; do
        [ -s "out/$f" ] || fail "verify: out/$f missing or empty"
    done
    [ -f outputs/metadata.yaml ] || { fail "verify: recorder did not finalise outputs/"; return; }
    python3 -c "import sys, rosbag2_py
for t in rosbag2_py.Info().read_metadata(sys.argv[1], '').topics_with_message_count:
    print(t.topic_metadata.name, t.message_count)" outputs > recorded_counts.txt \
        || { fail "verify: recorded bag unreadable"; return; }
    [ "$(count /fast_lio_sam/path_update)" -ge 1 ] 2>/dev/null \
        || fail "verify: no path update recorded"
    [ "$(grep -c loopNoiseQueue launch.log)" = 0 ] \
        || [ "$(count /fast_lio_sam/mapping/loop_closure_constraints)" -ge 1 ] 2>/dev/null \
        || fail "verify: loops accepted but no loop marker recorded"
    python3 "$TOOLS/start_check_ros2.py" "$BAG" . > start_check.log 2>&1
    case $? in
        0) stage start_check_nominal ;;
        1) fail "startup: start check (start_check.log)" ;;
        *) die "start check could not be made (start_check.log)" ;;
    esac
}

[ -z "$FAILURE" ] && wait_played
[ -z "$FAILURE" ] && wait_outputs
[ -z "$FAILURE" ] && wait_loops_quiet
[ -z "$FAILURE" ] && save
shutdown
verify
if [ -n "$FAILURE" ]; then
    echo "failure $FAILURE" > result.txt
    stage "result failure"
    exit 1
fi
echo nominal > result.txt
stage "result nominal"
exit 0
