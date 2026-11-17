#!/bin/bash
# Robot Arm installer for Linux. Run:  bash install_linux.sh   (or right-click → Run as a Program)
cd "$(dirname "$0")"
if ! python3 -c "import venv, ensurepip" 2>/dev/null; then
    echo "Installing Python (asks for your password)…"
    if command -v apt-get >/dev/null; then sudo apt-get update && sudo apt-get install -y python3 python3-venv python3-tk
    elif command -v dnf >/dev/null; then sudo dnf install -y python3 python3-tkinter
    elif command -v pacman >/dev/null; then sudo pacman -S --needed --noconfirm python tk
    else echo "Please install Python 3 with the venv module, then run this again"; exit 1; fi
fi
python3 install.py
status=$?
read -rp "Press Enter to close…" _
exit $status
