#!/usr/bin/env bash
# Launch Tkinter viewer with X11 owner when current shell is root in Docker.
set -euo pipefail
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-100}"
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
export DISPLAY="${DISPLAY:-:1}"
export XAUTHORITY="${XAUTHORITY:-/root/.Xauthority}"
VIEWER=/ws/docs/真机/tmp/commands/view_d435i_realtime.py

# X socket and authority file are owned by host desktop UID 1000 in this image.
if [ "$(id -u)" = 0 ] && [ -S "/tmp/.X11-unix/X${DISPLAY#:}" ]; then
  exec setpriv --reuid=1000 --regid=1000 --clear-groups \
    env ROS_DOMAIN_ID="$ROS_DOMAIN_ID" FASTDDS_BUILTIN_TRANSPORTS="$FASTDDS_BUILTIN_TRANSPORTS" \
    DISPLAY="$DISPLAY" XAUTHORITY="$XAUTHORITY" HOME=/tmp python3 "$VIEWER" "$@"
fi
exec python3 "$VIEWER" "$@"
