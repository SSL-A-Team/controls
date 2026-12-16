#!/usr/bin/env bash
# Supervise a run_capture.py --gate session: at each gate, verify the just-kept recording's bag
# (verify_bag.py) and, for star / straightaway runs, its leg metrics; release the gate (touch go)
# only if the bag verifies OK and every move ran, else stop the session (touch stop).
#
#   analysis/calibration/supervise_capture.sh SESSION_DIR RUN_LOG [QA_DIR]
set -uo pipefail
cd "$(dirname "$0")/../.."   # controls/
S="$1"; LOG="$2"; QA="${3:-/tmp/capture_qa}"
# gates already in the log were handled (SUPERVISE_PENDING=1: verify the last one anyway);
# session-end lines from before this supervisor started are ignored
seen=$(grep -oE "GATE: [a-z0-9_]+ kept" "$LOG" | tail -1 | awk '{print $2}')
[[ "${SUPERVISE_PENDING:-0}" == "1" ]] && seen=""
START=$(( $(wc -l < "$LOG") + 1 ))
while true; do
    if tail -n +"$START" "$LOG" | grep -qE "session stopped|session done|Traceback"; then
        echo "[$(date +%T)] session ended: $(tail -n +"$START" "$LOG" | grep -E 'session stopped|session done|Traceback' | tail -1)"
        exit 0
    fi
    gate=$(grep -oE "GATE: [a-z0-9_]+ kept" "$LOG" | tail -1 | awk '{print $2}')
    if [[ -n "$gate" && "$gate" != "$seen" && ! -e "$S/go" ]]; then
        seen="$gate"
        bag=$(ls -d "$S/${gate}"_2*/ 2>/dev/null | tail -1)
        echo "[$(date +%T)] === verifying $gate ($bag)"
        out=$(timeout 600 python3 analysis/calibration/verify_bag.py "$bag" 2>&1)
        echo "$out" | grep -E "^extended|^  (accel|motors_off|basic|error telemetry)|^RESULT"
        ok=0; echo "$out" | grep -q "^RESULT: OK" && ok=1
        npz=""
        case "$gate" in
            star*) npz=$(ls "$QA"/star/*"${gate}"_*.npz 2>/dev/null | tail -1) ;;
            straight_fwd_amax*) npz=$(ls "$QA"/straight/*straight1_amax"${gate#straight_fwd_amax}"_v40.npz 2>/dev/null | tail -1) ;;
            straight_side_amax*) npz=$(ls "$QA"/straight/*straight1_amax"${gate#straight_side_amax}"_v40_side.npz 2>/dev/null | tail -1) ;;
        esac
        if [[ -n "$npz" ]]; then
            python3 analysis/calibration/star_profile.py --fit-files "$npz" --brief 2>&1 | grep -E "^r2_"
        fi
        if [[ $ok == 1 ]]; then
            echo "{\"time\": \"$(date +%FT%T)\", \"name\": \"$gate\", \"status\": \"verified\", \"note\": \"verify_bag OK\"}" >> "$S/capture_log.jsonl"
            touch "$S/go"; echo "[$(date +%T)] $gate verified -> go"
        else
            echo "{\"time\": \"$(date +%FT%T)\", \"name\": \"$gate\", \"status\": \"verify failed\", \"note\": \"$(echo "$out" | grep '^RESULT' | tr '"' "'")\"}" >> "$S/capture_log.jsonl"
            touch "$S/stop"; echo "[$(date +%T)] $gate FAILED verification -> stop"
        fi
    fi
    sleep 2
done
