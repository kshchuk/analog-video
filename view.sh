#!/bin/zsh
# Live view through uvcgrab (our own USB capture instead of the macOS camera driver).
# usage: view.sh [frame_index]   1 = 640x480 in both firmware modes (default); see uvcgrab.c for the rest
# Extra env (PAD=1, DEBUG=1, ALT=n) is passed through to uvcgrab. With PAD=1 in YUY2 mode the short
# no-signal frames (the snow) are shown; they carry only the top ~332 rows, which are stretched back.
dir="${0:A:h}"
idx=${1:-1}
info=($("$dir/uvcgrab" --info $idx)) || exit 1   # e.g. "mjpeg 640x480" / "yuyv422 640x480"
fmt=$info[1] size=$info[2]
echo "receiver mode: $fmt $size"
if [[ $fmt == mjpeg ]]; then
  in=(-f mjpeg -framerate 50)
  vf=null
else
  in=(-f rawvideo -pixel_format yuyv422 -video_size $size -framerate 50)
  vf=null
  [[ -n $PAD && $size == 640x480 ]] && vf="crop=640:${ROWS:-330}:0:0,scale=640:480"
fi
# Ask for the password up front: otherwise the sudo prompt drowns in ffplay's output.
sudo -v || exit 1
sudo PAD=$PAD DEBUG=$DEBUG ALT=$ALT "$dir/uvcgrab" $idx 2>"$dir/last.log" \
  | ffplay -loglevel warning -fflags nobuffer -flags low_delay -framedrop -probesize 32 -analyzeduration 0 -sync ext "${in[@]}" -i - -vf "$vf"
echo "uvcgrab stats: $dir/last.log"
