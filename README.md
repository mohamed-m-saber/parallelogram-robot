# ArmX — parallelogram drawing robot arm

Control software for a 3-axis parallelogram robot arm that draws on paper with a pen. It turns
pictures into G-code, plans smooth pen paths and drives the arm's CAN motors through a USB driver
board. Everything runs from one desktop app with a browser dashboard.

<p>
  <img src="docs/drawing_robox_logo.png" width="49%" alt="Robox logo drawing (G-code preview)">
  <img src="docs/drawing_robox_band.png" width="49%" alt="ROBOX lettering drawing (G-code preview)">
</p>

## Features

- **Picture → G-code** ([image_to_gcode.py](image_to_gcode.py)), pure OpenCV, no cloud or AI service:
  - Line art and stencils: thin lines are traced once; wide black areas are outlined and filled with hatch or ring lines.
  - Photos: face detection (YuNet), automatic crop to head and shoulders, and a stencil style that keeps eyes, glasses and clothing details.
  - Equal-size round pupils, symmetric eyebrows, names drawn as hollow letters.
  - Stroke ordering that finishes one area before moving to the next, which cuts pen-up travel by 20–30 %.
- **Motion** ([app.py](app.py)):
  - Inverse and forward kinematics of the parallelogram linkage, with reach checks before anything moves.
  - Trajectory planning with speed and acceleration limits, and exact stops at sharp corners.
  - G-code runner supporting G0/G1/G2/G3, G4, units and absolute/relative modes.
  - Backlash and play compensation.
  - Paper levelling: the pen follows a non-level table, measured at 4 corners.
- **Driver board protocol:** USB serial link to the arm driver board (CAN motors, 500 ms watchdog, error and feedback registers, GPIO for a gripper).
- **Dashboard** ([dashboard.html](dashboard.html)):
  - Jog and HOME.
  - Hand placement: switch the motors off, move the arm by hand, then *HOLD HERE*.
  - G-code page with a top-view preview and a reachability check.
  - Sequence recorder with approach points, delays, digital I/O and IF/WHILE blocks.
  - Live motor feedback.
- **Diagnostics:** [can_check.py](can_check.py) shows a live view of which motors answer on the CAN bus, for cable wiggle tests. [board_test.py](board_test.py) tests the board, and [plot_drawing.py](plot_drawing.py) compares encoder tracks with the G-code.
- **Installers:** Windows, macOS and Linux installers create an "ArmX" desktop icon. [make_package.py](make_package.py) builds the Windows zip.

## Tech

Python 3.11 · Flask · NumPy · Shapely · OpenCV · pyserial · vanilla JS dashboard

## Run

```bash
pip install -r requirements.txt
python3 robot_arm.py          # starts the server and opens the dashboard
```

Or run the installer for your OS (`install_windows.bat`, `install_mac.command`, `install_linux.sh`),
which sets everything up and adds the desktop icon. All tunables live in [settings.json](settings.json).

Convert a picture from the command line:

```bash
python3 image_to_gcode.py photo.jpg --size 120 --out drawing.gcode
```

See [README.txt](README.txt) for the full user guide (placing the paper, paper level, sequences).
