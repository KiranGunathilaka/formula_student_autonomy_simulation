#!/bin/bash
# One CARLA run recorded as video: the CARLA window and the RViz window.
# Start the server in a window first, so its view can be recorded:
#   scripts/dev/carla_server.sh window Epic
#
# Usage: scripts/dev/record_run.sh <run name> <timeout s> [carla.launch.py args ...]
#   scripts/dev/record_run.sh demo_adsdv 900 car:=adsdv scenery:=dynamic
#
# Writes $FALCON_DEV/videos/<run name>/:
#   carla.mp4     the CARLA window (the view follows the car: spectator:=chase by default)
#   rviz.mp4      the RViz window
#   combined.mp4  both side by side, 720 px high
# Both are grabbed from $DISPLAY at 20 fps of wall time; only those two windows are
# grabbed, not the rest of the screen.  If the server runs off screen (no CARLA window),
# the script saves the chase camera of the car instead (frames/, chase.mp4, 20 frames
# per s of sim time).  The run itself is the same as run_carla.sh (report in runs/,
# bag in bags/).
name=$1; tmo=$2; shift 2
source "$(dirname "$0")/env.sh"
falcon_ros_env
out="$FALCON_DEV/videos/$name"
rm -rf "$out" "$FALCON_DEV/bags/$name"
mkdir -p "$out"

find_window() {   # $1: regex for the window title (xwininfo prints it in quotes)
  xwininfo -root -tree 2>/dev/null | grep -E "\"$1\"" | head -1 | awk '{print $1}'
}
grab() {          # $1: window id, $2: output file
  ffmpeg -loglevel error -y -f x11grab -draw_mouse 0 -framerate 20 -window_id "$1" -i "$DISPLAY" \
    -vf "scale=trunc(iw/2)*2:trunc(ih/2)*2" -c:v libx264 -preset veryfast -crf 23 \
    -pix_fmt yuv420p "$2" < /dev/null &
}

carla_win=$(find_window 'CarlaUE4[^"]*')
cam_args=()
if [ -n "$carla_win" ]; then
  echo "CARLA window $carla_win"
  case " $* " in *" spectator:="*) ;; *) cam_args+=(spectator:=chase) ;; esac
else
  echo "no CARLA window (server off screen): saving the chase camera instead"
  mkdir -p "$out/frames"
  cam_args+=(screenshot_dir:="$out/frames" screenshot_period:=0.05 screenshot_cameras:=chase
             screenshot_ext:=jpg screenshot_size:=1280x720)
fi

timeout --signal=INT --kill-after=20 "$tmo" ros2 launch falcon_bringup carla.launch.py \
  output_dir:="$FALCON_RUNS_DIR" run_name:="$name" exit_on_finish:=true \
  record:="$FALCON_DEV/bags/$name" rviz:=true "${cam_args[@]}" \
  "$@" > "$FALCON_DEV/logs/$name.log" 2>&1 &
launch=$!

# The RViz main window is titled "<config> - RViz".  Start both grabs together.
rviz_win=""
for _ in $(seq 120); do
  rviz_win=$(find_window '[^"]*- RViz')
  [ -n "$rviz_win" ] && break
  kill -0 $launch 2>/dev/null || break
  sleep 1
done
pids=()
if [ -n "$rviz_win" ]; then grab "$rviz_win" "$out/rviz.mp4"; pids+=($!); echo "recording RViz window $rviz_win"
else echo "no RViz window found"; fi
if [ -n "$carla_win" ]; then grab "$carla_win" "$out/carla.mp4"; pids+=($!); echo "recording CARLA window"; fi

wait $launch
echo "run $name finished rc=$?"
for p in "${pids[@]}"; do kill -INT "$p" 2>/dev/null; done
for p in "${pids[@]}"; do wait "$p" 2>/dev/null; done

left="$out/carla.mp4"
if [ -z "$carla_win" ] && [ -n "$(ls "$out/frames" 2>/dev/null)" ]; then
  ffmpeg -loglevel error -y -framerate 20 -pattern_type glob -i "$out/frames/chase_*.jpg" \
    -c:v libx264 -preset veryfast -crf 21 -pix_fmt yuv420p "$out/chase.mp4"
  left="$out/chase.mp4"
fi
if [ -s "$left" ] && [ -s "$out/rviz.mp4" ]; then
  # The chase camera runs on sim time: stretch RViz (wall time) to its length.
  k=1
  if [ "$left" = "$out/chase.mp4" ]; then
    dur() { ffprobe -v error -show_entries format=duration -of csv=p=0 "$1"; }
    k=$(python3 -c "print($(dur "$left") / $(dur "$out/rviz.mp4"))")
  fi
  ffmpeg -loglevel error -y -i "$left" -i "$out/rviz.mp4" -filter_complex \
    "[0:v]scale=-2:720[l];[1:v]setpts=${k}*PTS,scale=-2:720,fps=20[r];[l][r]hstack=inputs=2:shortest=1" \
    -c:v libx264 -preset veryfast -crf 23 -pix_fmt yuv420p "$out/combined.mp4"
fi
ls -la "$out" | grep mp4
