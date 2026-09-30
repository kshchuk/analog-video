#!/bin/zsh
# Usage:  fpv.sh           live view (lowest-latency ffplay settings)
#         fpv.sh rec [out] record to file (default ./fpv-<time>.mp4)
# Uses the normal macOS camera driver, no sudo. Works when the receiver is in its MJPEG mode (USB id
# 18ec:5850): those frames arrive complete. In the YUY2 mode (18ec:3399) 640x480 frames are cut short and
# macOS shows a green band or black; use view.sh there. Check the mode: ./uvcgrab --info
DEV="USB2.0 PC CAMERA"
DIR="${0:A:h}"
IN=(-f avfoundation -framerate 30 -video_size 640x480 -i "$DEV")
cleanup() { pkill -INT -f "ffmpeg.*avfoundation.*$DEV" 2>/dev/null; }
cleanup
trap 'cleanup; exit' INT TERM
# bring the receiver back if an interrupted uvcgrab session left it invisible to macOS
[[ -x "$DIR/uvcgrab" ]] && "$DIR/uvcgrab" --fix 2>/dev/null

if [[ "$1" == "rec" ]]; then
  out="${2:-fpv-$(date +%H%M%S).mp4}"
  echo "recording to $out (press q to stop)"
  ffmpeg -y "${IN[@]}" -c:v libx264 -preset veryfast -crf 23 -pix_fmt yuv420p "$out"
else
  ffplay -loglevel warning -fflags nobuffer -flags low_delay -framedrop -probesize 32 -analyzeduration 0 -sync ext "${IN[@]}"
fi
