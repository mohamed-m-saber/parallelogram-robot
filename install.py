#!/usr/bin/env python3
"""
Installs the Robot Arm app on this computer. Started by install_windows.bat, install_mac.command
or install_linux.sh (those first make sure Python is there). Each step is skipped when it is
already done, so it is safe to run again (for example after moving the folder):
  1. a private Python environment in .venv (the computer's own Python is not changed)
  2. the packages from requirements.txt, only if one is missing
  3. the "Robot Arm" icon on the desktop
  4. Linux: permission to use the board's USB port (the dialout group)
"""
import os, sys, subprocess, venv

HERE = os.path.dirname(os.path.abspath(__file__))
VENV = os.path.join(HERE, ".venv")
PY = os.path.join(VENV, "Scripts", "python.exe") if os.name == "nt" else os.path.join(VENV, "bin", "python")
MODULES = "flask, flask_cors, numpy, serial, shapely, cv2, matplotlib, scipy"   # what requirements.txt installs
ENV = {k: v for k, v in os.environ.items() if k not in ("PYTHONPATH", "PYTHONHOME")}   # e.g. ROS adds its own


def step(text):
    print(f"\n── {text}", flush=True)


def ok(text):
    print(f"   ✓ {text}", flush=True)


def fail(text):
    print(f"\n   ✗ {text}\n", flush=True)
    sys.exit(1)


need = (3, 11) if os.name == "nt" else (3, 9)
if sys.version_info < need:
    fail(f"Python {need[0]}.{need[1]} or newer is needed (this is {sys.version.split()[0]})")
print(f"Robot Arm installer — folder {HERE}, Python {sys.version.split()[0]}")

step("Python environment (.venv)")
if os.path.exists(PY) and subprocess.run([PY, "-c", "pass"], env=ENV).returncode == 0:
    ok("already there")
else:
    venv.EnvBuilder(with_pip=True, clear=True).create(VENV)
    ok("made")

step("Packages")
if subprocess.run([PY, "-c", f"import {MODULES}"], capture_output=True, env=ENV).returncode == 0:
    ok("all already installed")
else:
    print("   installing (needs the internet, a few minutes the first time)…", flush=True)
    r = subprocess.run([PY, "-m", "pip", "install", "--disable-pip-version-check", "-q",
                        "-r", os.path.join(HERE, "requirements.txt")], env=ENV)
    if r.returncode or subprocess.run([PY, "-c", f"import {MODULES}"], env=ENV).returncode:
        fail("Installing the packages failed — check the internet connection and run the installer again")
    ok("installed")

step("Desktop icon")
r = subprocess.run([PY, os.path.join(HERE, "make_shortcut.py")], capture_output=True, text=True, env=ENV)
if r.returncode:
    fail("Making the icon failed:\n" + r.stderr + r.stdout)
for line in r.stdout.splitlines()[1:-1]:
    ok(line.strip())

if sys.platform.startswith("linux"):
    import grp, getpass
    step("USB port permission")
    user = getpass.getuser()
    try:
        groups = [g.gr_name for g in grp.getgrall() if user in g.gr_mem] + [grp.getgrgid(os.getgid()).gr_name]
        if "dialout" in groups:
            ok("already allowed")
        else:
            print("   adding you to the 'dialout' group (asks for your password)…", flush=True)
            if subprocess.run(["sudo", "usermod", "-aG", "dialout", user]).returncode == 0:
                ok("done — log out and back in once for it to work")
            else:
                print("   ✗ not done: run  sudo usermod -aG dialout $USER  and log in again")
    except KeyError:
        print("   (no dialout group on this system — skipped)")

print("\nDone. Start it with the Robot Arm icon on the desktop.")
