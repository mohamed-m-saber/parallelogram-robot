ArmX (ROBOT ARM) — installation
================================

1. Unzip this folder where it should stay (e.g. Documents). If you move it later, run the installer again.
2. Run the installer for your computer (it needs the internet the first time):

   Windows : double-click  install_windows.bat
   macOS   : double-click  install_mac.command
             (first time: right-click → Open. If it still refuses, open Terminal, type  bash  and a space,
              drag the file into the window, press Enter.)
   Linux   : right-click  install_linux.sh → Run as a Program
             (or in a terminal:  bash install_linux.sh)

   It installs Python if needed, the packages, and puts an "ArmX" icon on the desktop.
   Anything already installed is skipped, so running it again is safe.

3. Plug in the arm driver board (USB) and switch on the motor power.
4. Click the ArmX icon. The dashboard opens in the browser and the board is found by itself.
   Press HOME to switch the motors on. FEEDBACK shows everything the board and motors report.
   Quit (bottom of the sidebar) switches the motors off and closes the app.

Linux only: the first time, right-click the desktop icon → Allow Launching. If the board is not
found, log out and in once (the installer gave you permission to use the USB port).

Pictures: on the G-code page, "Picture → G-code..." turns a picture into a drawing. Black-and-white
drawings (line art or stencils) give the best results: thin lines are drawn once, wide black areas
are outlined and filled with lines. A phone screenshot is cut down to the drawing by itself. In a
photo with a face, the background is left out and it is cropped to head and shoulders; "dark %" sets
how much of the face becomes black. Fill lines every 0 mm = outlines only (fastest). "Save" keeps the
G-code as a file. Tick "Stencil style" for photos and line drawings: they are made into bold black
shapes like a stencil (hair, beard, eyes and shadows solid). Leave it off for real stencil pictures. "at F" sets the speed of the fill lines (long
straight lines, so they can go faster); outlines and small details keep the normal speed.

Boxing: on the G-code page, "Boxing" moves the pen round a rectangle around the drawing, 2 cm above
the origin's Z (not touching the paper), so you can check the paper is big enough and in the right
place before pressing Run G-code. Height and speed: settings.json, "boxing".

Placing by hand: press STOP (the motors go off: support the arm) and move the arm by hand. While
the motors are off, the position boxes show where the arm really is. On the G-code page, put the pen
tip on the paper where the drawing's lower-left corner should be and press "Use arm position": that
becomes the origin, Z included. On the Sequence page, "Record Position" records where the arm is.
HOLD HERE (next to HOME) switches the motors on holding the arm where it is, without moving it.

Paper level (sidebar → Paper level): if the table or paper is not level, the pen floats above the
paper in some places and presses in others. Measure 4 points, the 4 corners of where you draw (any
order). For each: STOP, move the pen by hand to a few mm ABOVE the corner, HOLD HERE, lower it with
"Pen down" (0.5 mm, then 0.1 mm steps) until the tip just touches, then that point's "Set here".
Don't push the pen down by hand: it gets pushed in by a different amount each time. The app works
out how the paper tilts (and twists) from the 4 points and the pen follows it, at once, no restart.
The page shows the tilt and warns if the 4 points are more than 1 mm off one flat plane (warped
paper, or a point not measured right). Strength (%) sets how much of it the pen follows. Measure
again whenever the table or board is moved; "Clear all" = flat. Saved in settings.json
(robot.paper_points_cm, robot.paper_level_strength).

Sequence tab, Approach: press Approach (it lights up) and every Record Position records 3 steps:
4 cm above the point, the point, and 4 cm above it again (for picking and placing). Press it again
to record single points. The height is in settings.json (sequence.approach_cm). Delay (next to it)
works the same way: while it is lit, every step you record gets a 500 ms delay step after it
(settings.json sequence.auto_delay_ms); with Approach on too, each of the 3 points gets one. The numbers in the
recorded list (X, Y, Z, delay time, J4 angle) can be edited: click one, type, press Enter.

Sequence tab, inputs/outputs (as in the Arduino version, board firmware 1.3.0.0 or newer):
Digital Output (set PB12, PB13, PB14 or PB15 now, or record it), Conditional Logic (IF / WHILE an
input PA9, PA10 or PA15 is high or low → set an output or move to a position) and End Effector
(gripper or suction cup, always on PB10: closed/on = high, open/off = low; PB10 is kept for the
gripper only). IF checks the input once; WHILE keeps the output set (or, for a move, waits after
moving) while the input stays the same; STOP ends a wait. Outputs are 3.3 V logic: a pump, valve or
gripper needs a driver or relay. Every output is low when the board starts and when it loses the PC,
but the pins float for a moment while the board boots: give the gripper's driver a pull-down
resistor so it can't switch on then. Alarm and J4 have no pins on the board yet: those steps can be
recorded but are refused when run, before anything moves. Pin names and addresses: settings.json "io".

Zero position (after the arm was taken apart): Motor settings → Zero position. Press STOP (the motors
go off: support the arm), hold the arm in the 0° pose — base pointing straight ahead, upper arm
straight up, forearm level — and press "Save zero". The angles shown should then read 0.00°. Each
motor keeps its zero, also after power off. Then press HOME.

Settings (arm size, speeds, corrections, motor gains) are in settings.json; the dashboard's Apply
buttons save into it.
