#!/bin/bash
# Robot Arm installer for macOS. Double-click it (first time: right-click → Open).
# If macOS says it cannot run it, open Terminal and type:  bash <drag this file here>  then Enter.
cd "$(dirname "$0")"
PY=""
for p in /Library/Frameworks/Python.framework/Versions/3.1[1-9]/bin/python3 /opt/homebrew/bin/python3 /usr/local/bin/python3; do
    if [ -x "$p" ] && "$p" -c "import sys, venv, ensurepip; sys.exit(sys.version_info < (3, 9))" 2>/dev/null; then PY="$p"; break; fi
done
if [ -z "$PY" ]; then
    echo "Downloading Python 3.12 from python.org…"
    curl -fL -o /tmp/python-robot-arm.pkg https://www.python.org/ftp/python/3.12.7/python-3.12.7-macos11.pkg || { echo "Download failed — check the internet"; read -rp "Press Enter…" _; exit 1; }
    echo "Installing Python (asks for your Mac password)…"
    sudo installer -pkg /tmp/python-robot-arm.pkg -target / || { echo "Python install failed"; read -rp "Press Enter…" _; exit 1; }
    rm -f /tmp/python-robot-arm.pkg
    PY=/Library/Frameworks/Python.framework/Versions/3.12/bin/python3
fi
"$PY" install.py
status=$?
read -rp "Press Enter to close…" _
exit $status
