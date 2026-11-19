#!/usr/bin/env python3
"""Packs the files another computer needs into a zip (no backups, tracks or logs).
Unzip it there and run the installer for that OS (see README.txt).
    python3 make_package.py            → RobotArm.zip, for Windows, macOS and Linux
    python3 make_package.py windows    → ArmX_Windows.zip, Windows only: just the app (no G-code
                                          samples, no plotting tools)"""
import os, sys, glob, zipfile

HERE = os.path.dirname(os.path.abspath(__file__))
WINDOWS = len(sys.argv) > 1 and sys.argv[1].lower() == "windows"
FILES = ["README.txt", "install.py", "install_windows.bat", "install_mac.command", "install_linux.sh",
         "requirements.txt", "app.py", "robot_arm.py", "make_shortcut.py", "dashboard.html", "feedback.html",
         "settings.json", "icon.png", "icon.ico", "icon.icns", "plot_drawing.py", "fit_gcode.py",
         "image_to_gcode.py", "face_detection_yunet.onnx"]
if WINDOWS:                                   # the app only: no other systems' installers, no plotting tools
    FILES = [f for f in FILES if f not in ("install_mac.command", "install_linux.sh", "icon.icns",
                                           "plot_drawing.py", "fit_gcode.py")]
GCODE_SKIP = {"circle_mit.gcode", "scale_test_mit.gcode", "radial_ruler.gcode"}   # MIT-only or empty
EXECUTABLE = {"install_mac.command", "install_linux.sh", "robot_arm.py"}
TOP = "ArmX" if WINDOWS else "RobotArm"       # the folder inside the zip

files = FILES + ([] if WINDOWS else sorted(os.path.basename(p) for p in glob.glob(os.path.join(HERE, "*.gcode"))
                                          if os.path.basename(p) not in GCODE_SKIP
                                          and not os.path.basename(p).startswith("portrait_stencil")))
out = os.path.join(HERE, "ArmX_Windows.zip" if WINDOWS else "RobotArm.zip")
with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED) as z:
    for name in files:
        info = zipfile.ZipInfo.from_file(os.path.join(HERE, name), TOP + "/" + name)
        info.external_attr = (0o100755 if name in EXECUTABLE else 0o100644) << 16   # keeps the run permission
        info.compress_type = zipfile.ZIP_DEFLATED
        with open(os.path.join(HERE, name), "rb") as f:
            data = f.read()
        if WINDOWS and name == "requirements.txt":   # without the plotting tools' packages
            data = b"".join(l for l in data.splitlines(True)
                            if not l.split(b"#")[0].strip() in (b"matplotlib", b"scipy")
                            and b"plotting tools" not in l)
        z.writestr(info, data)
print(f"{out}: {len(files)} files, {os.path.getsize(out) / 1e3:.0f} kB")
