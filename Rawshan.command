#!/bin/bash
# Rawshan on macOS: one-click start (double-click in Finder, or ./Rawshan.command in Terminal).
# Starts the web server and opens the page; if the server is already running, only opens the page.
# First run: sets up .venv-mac and the camera SDK (setup_mac.sh), ~10 minutes.
#
#   ./Rawshan.command               normal start
#   ./Rawshan.command --sudo        camera with administrator rights (if macOS doesn't give the camera
#                                   to Rawshan without them -- docs/mac.md); asks for the Mac password
#   ./Rawshan.command --no-robot    any other options go to apps/web/server.py
cd "$(dirname "$0")" || exit 1
REPO="$(pwd)"
URL="http://localhost:8000/ui/"
STATE="http://localhost:8000/rawshan/api/state"

if curl -s -o /dev/null --max-time 2 "$STATE"; then
    echo "Rawshan already running - opening the page."
    open "$URL"
    exit 0
fi

if [ ! -x ".venv-mac/bin/python" ] || ! .venv-mac/bin/python -c "import pyorbbecsdk, open3d, fastapi" >/dev/null 2>&1; then
    echo "First start on this Mac: setting up .venv-mac and the camera SDK (setup_mac.sh)..."
    ./setup_mac.sh || { echo; read -r -p "Setup failed (see above). Press Enter to close."; exit 1; }
fi

USE_SUDO=0
ARGS=()
for a in "$@"; do
    if [ "$a" = "--sudo" ]; then USE_SUDO=1; else ARGS+=("$a"); fi
done

echo "Starting Rawshan... the browser opens in a few seconds."
echo "Keep this window open while working. To stop the server: close it or press Ctrl+C."
echo
( for _ in $(seq 60); do
      if curl -s -o /dev/null --max-time 1 "$STATE"; then open "$URL"; break; fi
      sleep 0.5
  done ) &

if [ "$USE_SUDO" = 1 ]; then
    # Files the server writes as root (scans in data/, calib/, the SDK's Log/) go back to this user after.
    ME="$(id -un)"
    trap 'sudo chown -R "$ME" "$REPO/data" "$REPO/calib" "$REPO/Log" 2>/dev/null' EXIT
    sudo -E .venv-mac/bin/python apps/web/server.py ${ARGS[@]+"${ARGS[@]}"}
else
    .venv-mac/bin/python apps/web/server.py ${ARGS[@]+"${ARGS[@]}"}
fi
echo
echo "Server stopped."
