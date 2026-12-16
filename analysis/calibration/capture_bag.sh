#!/usr/bin/env bash
# Record a capture session to a bag (zstd MCAP): the raw truth of everything the robot and the
# stack saw and sent, with firmware / bridge parameter snapshots before and after.
#
#   analysis/calibration/capture_bag.sh NAME [ROBOT ...]     e.g.  capture_bag.sh d1_star 2
#
# Run from controls/ in a ROS-sourced shell; Ctrl-C (SIGINT) stops it cleanly. Writes
# ${CAPTURE_BAG_DIR:-analysis/data/capture_bags}/NAME_<date>_<time>/ with the .mcap,
# metadata.yaml, params_start.json, params_end.json and git.txt (firmware/controls revisions).
#
# Recorded: robot feedback (basic, extended, error, connection; all robots), motion commands,
# raw SSL-Vision and referee, the vision filter's robots/ball, /field, all ROS parameter
# changes, /rosout. The per-script .npz files are convenience views of the same data.

set -euo pipefail
cd "$(dirname "$0")/../.."   # controls/

NAME="${1:?usage: capture_bag.sh NAME [ROBOT ...]}"
shift
ROBOTS=("$@")
[[ ${#ROBOTS[@]} -eq 0 ]] && ROBOTS=(2)

command -v ros2 >/dev/null || { echo "source /opt/ros/jazzy/setup.bash and the workspace first" >&2; exit 1; }

OUT="${CAPTURE_BAG_DIR:-analysis/data/capture_bags}/${NAME}_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$(dirname "$OUT")"
TOPICS='^(/robot_feedback/.*|/robot_motion_commands/.*|/vision_messages|/referee_messages|/yellow_team/.*|/blue_team/.*|/ball|/field|/parameter_events|/rosout|/joy)$'

# Test scripts publish motion commands VOLATILE; a VOLATILE subscription accepts both
# VOLATILE and TRANSIENT_LOCAL publishers (rosbag2 overrides are per topic). /field is
# latched by the field manager, so it is subscribed TRANSIENT_LOCAL to get the stored value.
QOS="${OUT}.qos.yaml"
{
    for i in $(seq 0 15); do
        printf '/robot_motion_commands/robot%d:\n  history: keep_last\n  depth: 100\n  reliability: reliable\n  durability: volatile\n' "$i"
    done
    printf '/field:\n  history: keep_last\n  depth: 1\n  reliability: reliable\n  durability: transient_local\n'
} > "$QOS"

{
    echo "firmware: $(git -C .. rev-parse HEAD 2>/dev/null) $(git -C .. status --short 2>/dev/null | wc -l) dirty"
    echo "controls: $(git rev-parse HEAD 2>/dev/null) $(git status --short 2>/dev/null | wc -l) dirty"
    git -C .. --no-pager diff --stat 2>/dev/null || true
    git --no-pager diff --stat 2>/dev/null || true
} > "${OUT}.git.txt"

if [[ "${CAPTURE_SNAPSHOT:-1}" != "0" ]]; then
    echo "parameter snapshot (start)..."
    python3 analysis/calibration/param_snapshot.py -r "${ROBOTS[@]}" --out "${OUT}.params_start.json" || true
fi

trap ':' INT TERM
echo "recording to $OUT  (Ctrl-C to stop)"
set +e
ros2 bag record -s mcap --storage-preset-profile zstd_fast --qos-profile-overrides-path "$QOS" \
    --disable-keyboard-controls -o "$OUT" -e "$TOPICS" &
REC=$!
wait $REC
# A signal interrupts the first wait; pass it on and wait for the recorder to close the bag.
# SIGTERM, not SIGINT: a non-interactive shell starts background jobs with SIGINT ignored.
kill -TERM $REC 2>/dev/null
wait $REC
status=$?
set -e
trap - INT TERM

if [[ "${CAPTURE_SNAPSHOT:-1}" != "0" ]]; then
    echo "parameter snapshot (end)..."
    python3 analysis/calibration/param_snapshot.py -r "${ROBOTS[@]}" --out "${OUT}.params_end.json" || true
fi
for f in params_start.json params_end.json qos.yaml git.txt; do
    [[ -f "${OUT}.${f}" && -d "$OUT" ]] && mv "${OUT}.${f}" "$OUT/${f}"
done
if [[ -d "$OUT" ]]; then
    ros2 bag info "$OUT" 2>/dev/null | grep -E 'Duration|Messages|Bag size' || true
    du -sh "$OUT"
else
    echo "no bag written (recorder exit $status)" >&2
    exit 1
fi
