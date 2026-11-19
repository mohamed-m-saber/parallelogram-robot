#!/usr/bin/env python3
"""
Puts an "ArmX" icon on the desktop that starts robot_arm.py (server + dashboard).
Run it once on each computer, with the Python that has the packages (pip install -r requirements.txt):
    Linux / macOS:  python3 make_shortcut.py        Windows:  py make_shortcut.py
Linux: also adds it to the applications menu. macOS: makes "ArmX.app" on the desktop.
"""
import os, sys, subprocess, plistlib, shutil

HERE = os.path.dirname(os.path.abspath(__file__))
LAUNCHER = os.path.join(HERE, "robot_arm.py")
NAME = "ArmX"


def linux():
    entry = (f"[Desktop Entry]\nType=Application\nName={NAME}\n"
             f"Comment=Start the drawing arm and open its dashboard\n"
             f'Exec="{sys.executable}" "{LAUNCHER}"\nPath={HERE}\nIcon={os.path.join(HERE, "icon.png")}\n'
             f"Terminal=false\nCategories=Utility;\n")
    try:
        desktop = subprocess.run(["xdg-user-dir", "DESKTOP"], capture_output=True, text=True).stdout.strip()
    except OSError:
        desktop = ""
    desktop = desktop or os.path.expanduser("~/Desktop")
    menu = os.path.expanduser("~/.local/share/applications")
    made = []
    for folder in (menu, desktop):
        os.makedirs(folder, exist_ok=True)
        path = os.path.join(folder, "robot-arm.desktop")
        with open(path, "w", encoding="utf-8") as f:
            f.write(entry)
        os.chmod(path, 0o755)
        subprocess.run(["gio", "set", path, "metadata::trusted", "true"], capture_output=True)  # GNOME: allow launching
        made.append(path)
    return made


def windows():
    pythonw = os.path.join(os.path.dirname(sys.executable), "pythonw.exe")   # no console window
    exe = pythonw if os.path.exists(pythonw) else sys.executable
    q = lambda v: "'" + v.replace("'", "''") + "'"                          # PowerShell string
    ps = (f"$p = Join-Path ([Environment]::GetFolderPath('Desktop')) {q(NAME + '.lnk')}\n"
          "$s = (New-Object -ComObject WScript.Shell).CreateShortcut($p)\n"
          f"$s.TargetPath = {q(exe)}\n$s.Arguments = {q(chr(34) + LAUNCHER + chr(34))}\n"
          f"$s.WorkingDirectory = {q(HERE)}\n$s.IconLocation = {q(os.path.join(HERE, 'icon.ico'))}\n"
          "$s.Description = 'ArmX - drawing arm dashboard'\n$s.Save()\n"
          # the icon of older versions ("Robot Arm") goes, so there is only one
          "$old = Join-Path ([Environment]::GetFolderPath('Desktop')) 'Robot Arm.lnk'\n"
          "if (Test-Path $old) { Remove-Item $old }\nWrite-Output $p\n")
    script = os.path.join(HERE, "make_shortcut.ps1")
    with open(script, "w", encoding="utf-8-sig") as f:                 # BOM: PowerShell reads it as UTF-8
        f.write(ps)
    try:
        out = subprocess.run(["powershell", "-NoProfile", "-ExecutionPolicy", "Bypass", "-File", script],
                             capture_output=True, text=True)
    finally:
        os.remove(script)
    if out.returncode or not out.stdout.strip():
        sys.exit("Could not make the shortcut:\n" + out.stderr)
    return [out.stdout.strip()]


def macos():
    app = os.path.expanduser(f"~/Desktop/{NAME}.app")
    shutil.rmtree(app, ignore_errors=True)
    os.makedirs(os.path.join(app, "Contents", "MacOS"))
    os.makedirs(os.path.join(app, "Contents", "Resources"))
    run = os.path.join(app, "Contents", "MacOS", "robot-arm")
    with open(run, "w") as f:
        f.write(f'#!/bin/bash\ncd "{HERE}"\nexec "{sys.executable}" "{LAUNCHER}"\n')
    os.chmod(run, 0o755)
    shutil.copy(os.path.join(HERE, "icon.icns"), os.path.join(app, "Contents", "Resources", "icon.icns"))
    with open(os.path.join(app, "Contents", "Info.plist"), "wb") as f:
        plistlib.dump({"CFBundleName": NAME, "CFBundleDisplayName": NAME, "CFBundleExecutable": "robot-arm",
                       "CFBundleIdentifier": "com.robox.robot-arm", "CFBundleIconFile": "icon.icns",
                       "CFBundlePackageType": "APPL", "CFBundleVersion": "1.0"}, f)
    return [app]


if __name__ == "__main__":
    made = {"win32": windows, "darwin": macos}.get(sys.platform, linux)()
    print("Made:\n  " + "\n  ".join(made))
    print(f"It runs: {sys.executable} {LAUNCHER}")
