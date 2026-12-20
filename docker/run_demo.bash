#!/usr/bin/env bash
# Headless MOAH playback demo: roscore + demo.launch (fake drivers, functional
# anthropomorphism controllers, TF routers, remapper) + evaluator + rosbag play of the
# paper's "How are you" Polhemus recording. Prints "[demo] RESULT: PASS|FAIL".
# Env: DEMO_BAG (bag path), DEMO_OUT (output dir, default: new temp dir),
#      DEMO_RATE (rosbag play rate, default 1.0), DEMO_SETTLE (s before playback, default 8)
#      DEMO_POLHEMUS_ORIGIN: cal2 (default) | cal1 | upstream  - map->polhemus_base origin
#        (cal1/cal2: the authors' calibrated origins kept as comments in dual_arm.xacro;
#         upstream: the active placeholder origin 0 -0.1 0.1)
set -u
source /home/moah/catkin_ws/devel/setup.bash
export ROSCONSOLE_STDOUT_LINE_BUFFERED=1
HERE="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
BAG="${DEMO_BAG:?set DEMO_BAG}"
OUT="${DEMO_OUT:-$(mktemp -d)}"
RATE="${DEMO_RATE:-1.0}"
SETTLE="${DEMO_SETTLE:-8}"
ORIGIN="${DEMO_POLHEMUS_ORIGIN:-cal2}"
mkdir -p "${OUT}"
URDF="${OUT}/dual_arm_${ORIGIN}.urdf"
xacro "$(rospack find moa_description)/urdf/dual_arm.xacro" > "${OUT}/dual_arm_upstream.urdf" || exit 2
python3 "${HERE}/set_polhemus_origin.py" "${OUT}/dual_arm_upstream.urdf" "${ORIGIN}" > "${URDF}" || exit 2
DONE="${OUT}/bag_done"
rm -f "${DONE}"
DUR=$(python3 -c "import rosbag,sys; b=rosbag.Bag(sys.argv[1]); print(b.get_end_time()-b.get_start_time())" "${BAG}")
echo "[run_demo] bag=${BAG} duration=${DUR}s rate=${RATE} polhemus_origin=${ORIGIN} out=${OUT}"

PIDS=()
cleanup() {
    for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null; done
    sleep 3
    for p in "${PIDS[@]}"; do kill -9 "$p" 2>/dev/null; done
}
trap cleanup EXIT

roscore > "${OUT}/roscore.log" 2>&1 & PIDS+=($!)
sleep 4
roslaunch "${HERE}/launch/demo.launch" urdf_file:="${URDF}" > "${OUT}/launch.log" 2>&1 & PIDS+=($!)
sleep "${SETTLE}"
grep -E "Controller Spawner: Loaded|Started controllers|Failed|ERROR" "${OUT}/launch.log" | head -20
python3 "${HERE}/evaluate.py" _out_dir:="${OUT}" _done_flag:="${DONE}" \
    _bag_duration:="$(python3 -c "print(${DUR}/${RATE})")" > "${OUT}/eval.log" 2>&1 &
EVAL=$!
sleep 2
rosbag play -q -r "${RATE}" "${BAG}" > "${OUT}/rosbag.log" 2>&1
sleep 1
touch "${DONE}"
wait "${EVAL}"
RC=$?
grep -c "nlopt failed" "${OUT}/launch.log" | sed 's/^/[run_demo] nlopt failures in launch log: /'
cat "${OUT}/eval.log"
exit "${RC}"
