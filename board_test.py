#!/usr/bin/env python3
"""Read-only check of the Robox arm driver board: nothing is written, nothing moves.
Do not run it while app.py is connected (two programs on one port mix their answers)."""
import struct, sys
import app as A

port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
b = A._Board(A._find_port(port))
A.bus = b
did = struct.unpack("<H", b.read(A.R_DEVICE_ID, 2))[0]
d = b.read(A.R_STATE, A.STATE_LEN)
fw = (d[3], d[2], d[1], d[0])
b.fw, b.has_mreg = fw, fw >= A.FW_MREG
print(f"Port {b.port}: DEVICE_ID 0x{did:04X} ({'OK' if did == A.BOARD_DEVICE_ID else 'NOT the arm driver'})")
print(f"Firmware {'.'.join(map(str, fw))}"
      + ("" if b.has_mreg else f"  (older than {'.'.join(map(str, A.FW_MREG))}: cannot switch the motors' mode)"))
print(f"CAN_STATE 0x{d[0x9E]:02X} (self-test {'PASS' if d[0x9E] & 0x80 else 'not passed'}), "
      f"watchdog trips {struct.unpack_from('<I', d, 0x80)[0]}")
print("Board mode per joint (1 MIT, 2 pos-vel):", list(b.read(A.R_MODE, 3)))
for j in range(3):
    pos = struct.unpack_from("<f", d, 0x0C + 12 * j)[0]
    err = d[0x92 + j]
    line = f"J{j+1}: {A.math.degrees(pos) * A.MOTOR_DIR[j]:7.2f} deg  status: {A.ERR_TEXT.get(err, err)}"
    if b.has_mreg:
        r = A._read_mregs(j)
        line += (f"  motor mode: {A.MOTOR_MODE_TEXT.get(r['mode'], r['mode'])}"
                 + (f", P/V/T_MAX {r['p_max']:g}/{r['v_max']:g}/{r['t_max']:g}, CAN timeout {r['can_timeout']}"
                    if r["known"] else " (motor registers not read yet: Connect reads them)"))
    print(line)
A.bus = None
b.close()
