#!/usr/bin/env bash
# The guided part of the Inmo tracking check (P3 Task 1: checks 3(c), 3(e) and Step 4), run with someone
# wearing the glasses. The operator reads each cue to the wearer and presses Enter.
#
#   tools/glasses/tracking_check_session.sh
#
# It launches the glasses app's tracking check (a green wireframe cube, world-locked 1.2 m ahead) and records
# the glasses' logcat (TrackingCheck stats, TrackingInput key/touch events, Inmo's tracker warnings and this
# script's TrackingCheckCue markers) to
#   .superpowers/sdd/2026-11-15-ar-model-display/session-logs/tracking-session-<time>.log
# with the raw touchpad events (getevent -lt) in ...-getevent.txt and the wearer's answers in ...-answers.txt.
# Before each cue it logs "CUE <id> | <text>", which the analysis uses to split the log:
#   tools/replay/.venv/bin/python tools/glasses/analyse_tracking_session.py <log>
# Type r then Enter at a gesture's prompt to repeat it; the analysis keeps the last attempt.
# Environment: ADB (default: adb on PATH, else the Android SDK's), GLASSES_SERIAL (default: YM00DEC8P06379).
set -euo pipefail

HERE=$(cd "$(dirname "$0")" && pwd)
REPO=$(cd "$HERE/../.." && pwd)
if [ -z "${ADB:-}" ]; then
  ADB=$(command -v adb || true)
  [ -n "$ADB" ] || ADB="$HOME/Library/Android/sdk/platform-tools/adb"
fi
SERIAL=${GLASSES_SERIAL:-YM00DEC8P06379}
APP=com.example.glass_transmitter
OUT_DIR="$REPO/.superpowers/sdd/2026-11-15-ar-model-display/session-logs"
STAMP=$(date +%Y%m%d-%H%M%S)
LOG="$OUT_DIR/tracking-session-$STAMP.log"
RAW="$OUT_DIR/tracking-session-$STAMP-getevent.txt"
ANSWERS="$OUT_DIR/tracking-session-$STAMP-answers.txt"

glasses() { "$ADB" -s "$SERIAL" "$@"; }

# The text goes through the glasses' shell inside single quotes, so cues never contain one.
marker() { glasses shell log -t TrackingCheckCue "'CUE $1 | $2'"; }

focus() { glasses shell dumpsys window | grep -m1 mCurrentFocus || true; }

# A gesture may send Home or open something else; bring the check back without a new tracking session.
ensure_focus() {
  local now
  now=$(focus)
  if [[ "$now" == *"Application Error"* ]]; then
    echo "  !! A crash dialog is showing on the glasses: $now"
    echo "     Inmo's tracking service may have crashed. Stop and tell the controller."
  elif [[ "$now" != *"$APP"* ]]; then
    echo "  !! The check lost focus ($now). Bringing it back."
    marker refocus "check brought back to the front"
    glasses shell am start -n "$APP/.MainActivity" >/dev/null
    sleep 1
  fi
}

last_stats() { grep "TrackingCheck: stats" "$LOG" | tail -1 | sed -E 's/ view=.*//' | cut -c19- || true; }

PIDS=()
cleanup() {
  # macOS's bash 3.2 treats an empty array as unset under set -u.
  for pid in ${PIDS[@]+"${PIDS[@]}"}; do kill "$pid" 2>/dev/null || true; done
}
trap cleanup EXIT

glasses get-state >/dev/null || { echo "Glasses $SERIAL not found by adb" >&2; exit 1; }
mkdir -p "$OUT_DIR"

glasses shell input keyevent KEYCODE_WAKEUP
glasses logcat -c
# adb itself goes in the background (not the glasses function's subshell) so cleanup can stop it.
"$ADB" -s "$SERIAL" logcat -v threadtime -s TrackingCheck:V TrackingInput:V TrackingCheckCue:V InmoArSession:V \
  ContentValues:V VIO_INTERNAL:W inmo:W AndroidRuntime:E > "$LOG" &
PIDS+=($!)
# -tt gives getevent a terminal so it writes each line at once; without one it buffers 4 KiB and loses the
# tail when stopped. stdin comes from /dev/null so it can't take the operator's Enter presses.
"$ADB" -s "$SERIAL" shell -tt getevent -lt < /dev/null > "$RAW" 2>/dev/null &
PIDS+=($!)
glasses shell am start -S -n "$APP/.MainActivity" --ez debug_tracking_check true >/dev/null
echo "Recording to $LOG"
echo "Waiting 8 s for tracking to start..."
sleep 8
echo "Latest stats: $(last_stats)"
STATS=$(last_stats)
RATE=$(sed -nE 's/.* rate=([0-9.]+).*/\1/p' <<<"$STATS")
if [ -z "$RATE" ] || [ "${RATE%.*}" -lt 100 ] || [[ "$STATS" == *"pose=[0.00000,0.00000,0.00000,"* ]]; then
  echo "  !! Tracking looks unhealthy (rate under 100/s, or the position stuck at zero)."
  read -r -p "  Continue anyway? [y/N] " go
  [[ "$go" == y* ]] || exit 1
fi
ensure_focus

STEP=0
announce() {
  STEP=$((STEP + 1))
  echo
  echo "[$STEP] $1"
}

# A head-motion cue: the segment starts when the wearer is ready and ends with a "between" marker.
motion_cue() {
  local id=$1 text=$2 seconds=${3:-}
  announce "$text"
  read -r -p "    Enter to start... " _
  marker "$id" "$text"
  if [ -n "$seconds" ]; then
    for ((left = seconds; left > 0; left--)); do printf "\r    %2d s " "$left"; sleep 1; done
    printf "\r    done  \n"
  else
    read -r -p "    Enter when done... " _
  fi
  marker between "between cues"
  echo "    $(last_stats)"
}

ask() {
  local id=$1 question=$2 answer
  echo
  echo "    Ask the wearer: $question"
  read -r -p "    Their answer, verbatim: " answer
  printf '%s | %s | %s\n' "$id" "$question" "$answer" >> "$ANSWERS"
}

gesture_cue() {
  local id=$1 text=$2 again
  announce "$text"
  while true; do
    marker "$id" "$text"
    read -r -p "    Enter when done (r to repeat)... " again
    [[ "$again" == r* ]] || break
  done
  marker between "between cues"
  ensure_focus
}

echo
echo "The wearer should see a green wireframe cube about 1.2 m ahead."
motion_cue hold_still "Look straight ahead, head level, and hold still for 5 seconds." 5
motion_cue yaw "Keep your head level and turn it slowly left and right a few times, looking past the cube on both sides."
ask turn "Does the cube stay put in the room when you turn your head?"
motion_cue nod "Nod slowly up and down a few times, looking above and below the cube."
motion_cue walk "Walk a few steps around the cube, keeping it in view, then come back."
ask walk "Does the cube stay put in the room when you walk around it?"

for side in right left; do
  gesture_cue "${side}_tap" "One-finger tap on the $side temple touchpad."
  gesture_cue "${side}_double_tap" "One-finger double tap on the $side temple touchpad."
  gesture_cue "${side}_long_press" "One-finger long press (about 2 s) on the $side temple touchpad."
  gesture_cue "${side}_swipe_forward" "One-finger swipe forward (towards the eyes) on the $side temple touchpad."
  gesture_cue "${side}_swipe_back" "One-finger swipe back (towards the ear) on the $side temple touchpad."
  gesture_cue "${side}_swipe_up" "One-finger swipe up on the $side temple touchpad."
  gesture_cue "${side}_swipe_down" "One-finger swipe down on the $side temple touchpad."
  gesture_cue "${side}_two_finger_long_press" "Two-finger long press (about 2 s) on the $side temple touchpad."
done

marker END "session over"
sleep 1
echo
echo "Done. Log: $LOG"
echo "Raw touchpad events: $RAW"
echo "Answers: $ANSWERS"
echo "Analyse: tools/replay/.venv/bin/python tools/glasses/analyse_tracking_session.py $LOG"
echo "The check is still running on the glasses; stop it with: $ADB -s $SERIAL shell am force-stop $APP"
