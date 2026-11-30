#!/usr/bin/env bash
# Turn a capture into a README GIF (host, needs ffmpeg):
#   bash scripts/gif/to_gif.sh <capture.mp4> <out.gif> <start s> <end s> <speed-up> <crop w:h:x:y> \
#        <out width> "<caption>"
# Example: ... capture.mp4 docs/media/task_a.gif 0 210 8 1280:690:0:40 720 "Task A (8x)"
set -e
IN=$1; OUT=$2; SS=$3; TO=$4; SPEED=$5; CROP=$6; WIDTH=$7; CAP=$8
FONT=$(fc-match -f '%{file}' 'DejaVu Sans:bold' 2>/dev/null || true)
F="trim=start=$SS:end=$TO,setpts=(PTS-STARTPTS)/$SPEED,fps=8,crop=$CROP,scale=$WIDTH:-2:flags=lanczos"
[ -n "$CAP" ] && F="$F,drawtext=fontfile=$FONT:text='$CAP':x=10:y=10:fontsize=18:fontcolor=white:box=1:boxcolor=black@0.6:boxborderw=6"
ffmpeg -hide_banner -loglevel error -y -i "$IN" \
  -vf "$F,split[a][b];[a]palettegen=max_colors=96:stats_mode=diff[p];[b][p]paletteuse=dither=bayer:bayer_scale=4:diff_mode=rectangle" \
  "$OUT"
echo "$OUT: $(du -h "$OUT" | cut -f1)"
