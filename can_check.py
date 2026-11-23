#!/usr/bin/env python3
"""
CAN check of the arm: for about 30 s, twice a second, shows which motors answer the board and the
board's CAN error counters. Wiggle the motor cables while it runs: the line that turns SILENT
shows which cable / connector loses contact.

Nothing moves: it only sends "motors off" (the same request ArmX sends when it connects), which a
healthy, powered, connected motor always answers. Close the ArmX app first (Quit in the sidebar):
two programs cannot use the board's port at once.

    python3 can_check.py            (Windows: .venv\\Scripts\\python can_check.py)
    python3 can_check.py 60         (run 60 s)
"""
import os, struct, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
os.environ.setdefault("ROBOT_SETTINGS", os.path.join(HERE, "settings.json"))
import app as A                                     # only its board protocol is used; no server starts

SECONDS = float(sys.argv[1]) if len(sys.argv) > 1 else 30.0
CAN_STATES = {0: "no CAN chip", 1: "normal", 2: "WARNING (errors)", 3: "ERROR-PASSIVE (many errors)", 4: "BUS-OFF"}


def u32(b, addr):
    return struct.unpack("<I", b.read(addr, 4))[0]


dev = A._find_board()
if dev is None:
    sys.exit("The arm driver board is not plugged in (USB).")
try:
    b = A._Board(dev)
except Exception as e:
    sys.exit(f"Cannot open {dev} ({e}). Is the ArmX app still running? Press Quit in its sidebar first.")

try:
    did = struct.unpack("<H", b.read(A.R_DEVICE_ID, 2))[0]
    if did != A.BOARD_DEVICE_ID:
        sys.exit(f"{dev} is not the arm driver board (DEVICE_ID 0x{did:04X})")
    fw = b.read(A.R_STATE, 4)
    sys_state, can_state = b.read(0xD090, 1)[0], b.read(0xD09E, 1)[0]
    ids = list(b.read(0xD11E, 3))
    print(f"Board on {dev}, firmware {fw[3]}.{fw[2]}.{fw[1]}.{fw[0]}")
    print(f"CAN chip self-test: {'PASS' if can_state & 0x80 else 'FAILED'}, CAN ready: {'yes' if sys_state & 0x08 else 'NO'}")
    print(f"Motor CAN IDs the board uses: J1={ids[0]}, J2={ids[1]}, J3={ids[2]} (normally 1, 3, 5)")
    b.write(A.R_CONFIG, struct.pack("<H", A.CONFIG_MSG))
    b.write(A.R_MSG_CNT, [0])
    print(f"\nWatching for {SECONDS:g} s — wiggle the cables now (Ctrl+C stops):\n")
    print("  time   J1        J2        J3        CAN bus          TEC REC")
    seen = [0, 0, 0]
    polls = 0
    t0 = last_off = time.monotonic()
    b.write(A.R_ACTION, [2])                         # motors off: every motor answers this
    while time.monotonic() - t0 < SECONDS:
        time.sleep(0.5)
        if time.monotonic() - last_off >= 1.0:       # ask again each second
            b.write(A.R_ACTION, [2])
            last_off = time.monotonic()
        d = b.read(A.R_STATE, A.STATE_LEN)          # also keeps the board's watchdog fed
        ages = [struct.unpack_from("<H", d, 0x84 + 2 * j)[0] for j in range(3)]
        errs = [d[0x92 + j] for j in range(3)]
        tec, rec, _, st = b.read(0xD09B, 4)
        alive = [a < 1500 and e != 255 for a, e in zip(ages, errs)]
        polls += 1
        seen = [s + a for s, a in zip(seen, alive)]
        cells = []
        for j in range(3):
            if not alive[j]:
                cells.append("SILENT   ")
            elif 8 <= errs[j] <= 14:
                cells.append(f"{A.ERR_TEXT[errs[j]][:9]:9s}")
            else:
                cells.append("ok       ")
        print(f"  {time.monotonic() - t0:5.1f}  {cells[0]} {cells[1]} {cells[2]} "
              f"{CAN_STATES.get(st & 7, st & 7):16s} {tec:3d} {rec:3d}", flush=True)
except KeyboardInterrupt:
    pass
finally:
    try:
        n = b.read(A.R_MSG_CNT, 1)[0]
        codes = list(b.read(A.R_MSG_BUF, n)) if n else []
    except Exception:
        codes = []
    b.close()

print("\nSummary:")
for j in range(3):
    share = seen[j] / max(polls, 1)
    verdict = "answered all the time" if share == 1 else ("NEVER answered" if share == 0
                                                          else f"answered {share:.0%} of the time (loose contact?)")
    print(f"  J{j+1}: {verdict}")
msgs = []
for c in codes:
    msgs.append(f"J{c & 0x0F}: {A.MOTOR_MSG_TEXT.get(c >> 4, hex(c))}" if c >= 0x10 else A.BOARD_MSG_TEXT.get(c, hex(c)))
if msgs:
    print("  Board messages: " + "; ".join(msgs))
silent = [j for j in range(3) if seen[j] < polls]
if not silent:
    print("  CAN looks fine while it ran.")
elif all(seen[j] == 0 for j in silent) and len(silent) == 1:
    print(f"  Only J{silent[0] + 1} is silent: its CAN wires (CAN-H/CAN-L) or its power connector, or its CAN ID.")
else:
    print("  Motors drop in and out: a loose CAN connector or wire on the shared bus (board connector, or between the motors).")
