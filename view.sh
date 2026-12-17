#!/bin/bash
# view.sh -- watch one simulation in SUMO's GUI, running the Docker image on your display.
# Run from a terminal in your desktop session (X11 or Wayland with Xwayland).
# Arguments are passed to view.py, e.g.
#   ./view.sh --attack deceptive --start 9.4 --dur 2 --policy "ACC fallback"
set -euo pipefail
IMAGE=${IMAGE:-awn-ntn}
: "${DISPLAY:?DISPLAY is not set: run this from a terminal in your desktop session}"

# let processes of your own user (the container runs as you) open windows
command -v xhost >/dev/null && xhost +SI:localuser:"$(id -un)" >/dev/null

args=(-e DISPLAY -e HOME=/tmp -v /tmp/.X11-unix:/tmp/.X11-unix:ro)
if [ -n "${XAUTHORITY:-}" ] && [ -f "$XAUTHORITY" ]; then
    args+=(-e XAUTHORITY=/tmp/.Xauthority -v "$XAUTHORITY:/tmp/.Xauthority:ro")
fi
case "$DISPLAY" in :*) ;; *) args+=(--network host) ;; esac   # e.g. ssh -X (localhost:10.0)

exec docker run --rm -it --user "$(id -u):$(id -g)" "${args[@]}" "$IMAGE" python3 view.py "$@"
