# Robox 3DOF Arm Driver - host and GUI guide

For the engineer who writes the PC software (GUI) for the robotic arm. It says how to connect to the arm
driver board, how to read and command the three joints, and the rules the GUI must follow to stay safe.
Everything here matches firmware 1.2.1.0 (r5.1, 2026-10-26). The register tables are generated from the
device map `Docs/robox_arm_map.json` by `Tools/make_gui_guide.py`; the firmware reference is
`Docs/FIRMWARE.md`.

## 1. The system in one picture

```
 PC (your GUI)                 arm driver board                        CAN bus 1 Mbps
 +-----------+   USB (CDC)    +----------------------+   SPI   +---------+      +-----------------+
 |           |<-------------->| STM32F401 Blackpill  |<------->| MCP2515 |<---->| joint 1  ID 1   |
 |  EVRe     |                | EVRe device          |         | TJA1050 |  +-->| joint 2  ID 3   |
 |  master   |   RS-485       | slave ID 1           |         +---------+  +-->| joint 3  ID 5   |
 |           |<-------------->| 230400 8N1 (HW-519)  |                          | Damiao DM-J4340 |
 +-----------+                +----------------------+                          +-----------------+
```

- The GUI never talks CAN. It reads and writes registers on the board with **EVRe**, a small register
  protocol (section 3). The board turns the registers into Damiao motor frames at a fixed rate (500 per
  second per motor by default) and turns the motors' answers back into registers.
- One bank of 440 bytes holds everything: the state of the board and of the three joints (read-only)
  and the commands and settings (read-write). One request reads all of it.

## 2. Connecting

| Item | Value |
|---|---|
| USB | CDC virtual COM port, VID 0x1209 PID 0x0004. The baud rate you open it with does not matter |
| Name in Device Manager | "Robox 3DOF Arm Driver (COMx)" once the driver package is installed (`Turjman\USB_Drivers\usb_driver.ps1 -Vid 1209 -Pid 0004 -Name "Robox 3DOF Arm Driver" -Provider Robox -Install`); without it Windows shows "USB Serial Device (COMx)" and it works the same |
| Find the port | by USB ID 1209:0004, never by COM number (it changes) |
| RS-485 (optional) | 230400 baud, 8N1, half duplex, the same registers and slave ID. No AUTO_SEND on RS-485 |
| EVRe slave ID | 1 (register SLAVE_ID) |
| DEVICE_ID (0xA000) | 0x2004: check it after connecting, it says the board really is the arm driver |
| FW_VERSION (0xD000) | 0x01020100 = 1.2.1.0 (one byte each, major first in the top byte) |
| Answer time | USB: 1-2 ms. Use a 100 ms timeout. RS-485: a whole-bank read is 13 ms on the wire |

**One request at a time.** Send a request, wait for its answer (or the timeout), then send the next. The
board answers in order; it does not queue answers for you.

## 3. EVRe in five minutes

Full specification: `EVRe/docs/PROTOCOL.md` in the teknile repository (EVRe is teknile's protocol,
Apache-2.0). What a GUI needs:

```
 offset  0     1       2        3..4             5..6          7 ..       len-3..len-2   len-1
        +----+-------+--------+----------------+--------------+----------+--------------+-----+
        | 7B | slave | fn     | register offset| register cnt | data (n) | CRC (lo, hi) | 7D  |
        +----+-------+--------+----------------+--------------+----------+--------------+-----+
 len = 10 + n.  Everything little endian.  One register = one byte.  Floats: IEEE-754 single, LE.
```

| Code | Name | Direction | Data |
|---|---|---|---|
| 0xAA | READ | to the board | none |
| 0xAB | READ_RESP | to the GUI | n bytes |
| 0xEA | WRITE | to the board, no answer | n bytes |
| 0xEB | WRITE_ACK | to the board | n bytes |
| 0xEC | WRITE_ACK_RESP | to the GUI | none: the write was applied; it repeats the request's offset and count |
| 0xEE | ERROR_RESP | to the GUI | 1 byte: the error code |

CRC: CRC-16/X-25 over every byte before the CRC field (start byte included):

```python
def crc16(data):                  # poly 0x1021 reflected (0x8408), init 0xFFFF, final XOR 0xFFFF
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
    return crc ^ 0xFFFF
```

```c
uint16_t crc16(const uint8_t *p, int n) {
    uint16_t crc = 0xFFFF;
    while (n--) {
        crc ^= *p++;
        for (int i = 0; i < 8; ++i) crc = (crc & 1) ? (crc >> 1) ^ 0x8408 : crc >> 1;
    }
    return crc ^ 0xFFFF;
}
```

Error codes in an ERROR_RESP: 1 bad CRC, 2 unknown function, 3 permission denied (a write to a read-only
register), 4 start address outside the bank, 5 count past the end of the bank, 7 wrong slave, 12 length
mismatch. A bad CRC or a wrong slave ID gets **no** answer at all: a timeout means a CRC error, a wrong
address or a dead link.

Test your frame code against these (slave 1; every one of them was built with the CRC above):

| Request | Bytes |
|---|---|
| Read the whole device bank (0xD000, 440 bytes) | 7B 01 AA 00 D0 B8 01 D1 23 7D |
| Read DEVICE_ID + STATUS + CONFIG (0xA000, 6 bytes) | 7B 01 AA 00 A0 06 00 FE 12 7D |
| Read joint 1 position, velocity, torque (M1_POS, 12 bytes) | 7B 01 AA 0C D0 0C 00 62 F8 7D |
| WRITE_ACK M1_P_DES..M1_T_FF = 0.5, 0, 8, 1, 0 | 7B 01 EB A0 D0 14 00 00 00 00 3F 00 00 00 00 00 00 00 41 00 00 80 3F 00 00 00 00 17 2C 7D |
| WRITE_ACK M1_ENABLE = 1 | 7B 01 EB 1B D1 01 00 01 BF C0 7D |
| WRITE_ACK M1_ENABLE = 0 | 7B 01 EB 1B D1 01 00 00 36 D1 7D |
| WRITE_ACK ACTION = 2 (disable all motors) | 7B 01 EB 26 D1 01 00 02 81 5A 7D |
| WRITE_ACK CONFIG = AUTO_SEND at 100 Hz (0x4F08) | 7B 01 EB 04 A0 02 00 08 4F 6C 94 7D |
| WRITE_ACK CONFIG = AUTO_SEND at 1000 Hz (0x0708) | 7B 01 EB 04 A0 02 00 08 07 20 5A 7D |
| WRITE_ACK CONFIG = 0 (AUTO_SEND and messages off) | 7B 01 EB 04 A0 02 00 00 00 5F E0 7D |
| WRITE_ACK CONFIG = DFU (0x0010) | 7B 01 EB 04 A0 02 00 10 00 CE 75 7D |

Three ready-made ways to talk to the board, if your GUI may use them:

- **EVRe Studio** with `Docs/robox_arm_map.json`: every register by name, live, with plots. Use it next to
  your GUI to see what the board really holds.
- **The `evre` Python package** (teknile EVRe repository, `studio/python`): `evre.connect_serial(port,
  230400, "Docs/robox_arm_map.json")`, then `dev["M1_POS"]`, `dev.write("M1_KP", 8.0)`, `dev.read_all()`.
- **Reference scripts** in `Tools/Bench/`: `arm_evre_test.py` (connect, read the whole bank, enter DFU) and
  `arm_move_test.py` (enable joint 1, move +-30 deg, disable: the safe sequence of section 6 in code).

## 4. The joints

| Joint | Register prefix | Motor CAN ID | Master ID (its answers) | Range of P_DES and POS |
|---|---|---|---|---|
| 1 | M1_ | 1 | 0 | -3.14 .. +3.14 rad |
| 2 | M2_ | 3 | 2 | -3.14 .. +3.14 rad |
| 3 | M3_ | 5 | 4 | -3.14 .. +3.14 rad |

- Units: position rad, velocity rad/s, torque N.m (output shaft), temperatures deg C. 1 rad = 57.30 deg.
- The position is the motor's single-turn absolute position of its output shaft: it survives a power cycle.
  M?_CMD = 1 (save zero) sets today's position as 0, inside the motor; only while the joint is disabled.
- The motors run in **MIT mode** (CTRL_MODE 1 in all three; to use another mode, see section 6.4): the motor applies
  `torque = KP x (P_DES - POS) + KD x (V_DES - VEL) + T_FF`, limited by the motor.
  KP 0..500 N.m/rad, KD 0..5 N.m.s/rad. **KD must not be 0 while KP is above 0** (the motor can oscillate).
- Proven on the bench (joint 1, no load): KP 8, KD 1 moves smoothly and stops about 3 deg short of the target
  (gearbox friction against KP 8). A higher KP stops closer; tune it on the real arm, step by step.
- P_MAX / V_MAX / T_MAX (3.14 / 40 / 28) must equal what is set in the motors (Damiao's debugging
  assistant). Do not change them unless the motors were changed: a wrong value scales every position.

## 5. Registers

### 5.1 Reserved bank (every EVRe device has it)

| Address | Name | Type | Unit | Values | Meaning |
|---|---|---|---|---|---|
| 0xA000 | DEVICE_ID | u16 |  | default 0x2004 | which device this is |
| 0xA002 | STATUS | u16 |  |  | protocol revision and capabilities |
| 0xA004 | CONFIG | u16 |  |  | HEARTBEAT, SYS_RESET, MSG_ENABLE, AUTO_SEND, DFU |
| 0xA006 | MSG_CNT | u8 |  |  | messages queued; any write clears the queue |
| 0xA007 | MSG_BUFFER | bytes |  |  | message codes; a write to index i acknowledges it |

- STATUS: bit 7:0 protocol revision, bit 8 CAP_ERROR_FRAME, bit 9 CAP_BROADCAST, bit 10 CAP_MSG, bit 11 CAP_AUTO_SEND, bit 12 CAP_DFU, bit 13 CAP_STATIC.
- CONFIG: bit 0 HEARTBEAT, bit 1 SYS_RESET, bit 2 MSG_ENABLE, bit 3 AUTO_SEND, bit 4 DFU, bit 15:8 AUTO_SEND prescaler. Write the whole 16-bit word.
- Messages: set CONFIG.MSG_ENABLE, then poll MSG_CNT (0xA006); MSG_BUFFER (0xA007 ..) holds MSG_CNT codes.
  Writing any value to MSG_CNT clears them all (simplest). To acknowledge single messages write their index
  in MSG_BUFFER, highest index first. Codes: 0x01 host watchdog fired (WD_ACTION in force), 0x02 DFU refused (a motor is enabled), 0x03 SYS_RESET refused, 0x04 CAN bus-off, 0x05 CAN error passive, 0x06 a write to a global register was refused. Motor m = 1..3: 0x1m fault reported, 0x2m feedback lost, 0x3m motor disabled itself (ERR 1 -> 0), 0x4m enable failed (no ERR = 1 within 1 s), 0x5m a write to this motor was refused. Queued only while CONFIG.MSG_ENABLE is set. Acknowledge highest index first. 0x6m motor m: a motor register read or write got no answer or the motor kept another value (an enable waiting for it is refused); 0x7m motor m: its P/V/T_MAX differ from the board's, enable refused.

### 5.2 Read-only state (0xD000 - 0xD09F)

| Address | Name | Type | Unit | Values | Meaning |
|---|---|---|---|---|---|
| 0xD000 | FW_VERSION | u32 |  |  | firmware version major.minor.patch.build, one byte each |
| 0xD004 | UPTIME | u32 | ms |  | time since reset |
| 0xD008 | LOOP_MAX | u32 | us |  | longest main-loop pass in the last second |
| 0xD00C | M1_POS | f32 | rad |  | position from the feedback (16-bit mapped on +-P_MAX) |
| 0xD010 | M1_VEL | f32 | rad/s |  | velocity from the feedback (12-bit mapped on +-V_MAX) |
| 0xD014 | M1_TORQUE | f32 | N.m |  | torque from the feedback (12-bit mapped on +-T_MAX) |
| 0xD018 | M2_POS | f32 | rad |  | position from the feedback (16-bit mapped on +-P_MAX) |
| 0xD01C | M2_VEL | f32 | rad/s |  | velocity from the feedback (12-bit mapped on +-V_MAX) |
| 0xD020 | M2_TORQUE | f32 | N.m |  | torque from the feedback (12-bit mapped on +-T_MAX) |
| 0xD024 | M3_POS | f32 | rad |  | position from the feedback (16-bit mapped on +-P_MAX) |
| 0xD028 | M3_VEL | f32 | rad/s |  | velocity from the feedback (12-bit mapped on +-V_MAX) |
| 0xD02C | M3_TORQUE | f32 | N.m |  | torque from the feedback (12-bit mapped on +-T_MAX) |
| 0xD030 | M1_RX_CNT | u32 |  |  | feedback frames received |
| 0xD034 | M2_RX_CNT | u32 |  |  | feedback frames received |
| 0xD038 | M3_RX_CNT | u32 |  |  | feedback frames received |
| 0xD03C | M1_TX_CNT | u32 |  |  | frames sent to this motor |
| 0xD040 | M2_TX_CNT | u32 |  |  | frames sent to this motor |
| 0xD044 | M3_TX_CNT | u32 |  |  | frames sent to this motor |
| 0xD048 | CAN_RX_CNT | u32 |  |  | frames taken from the MCP2515 (after the filters) |
| 0xD04C | CAN_TX_CNT | u32 |  |  | frames loaded and requested |
| 0xD050 | CAN_BUS_OFF_CNT | u32 |  |  | bus-off events |
| 0xD054 | CAN_RX_OVF_CNT | u32 |  |  | frames lost: RX buffer overflow or software queue full |
| 0xD058 | CAN_TX_TIMEOUT_CNT | u32 |  |  | TX buffers aborted after 3 ms pending (no ACK, bus busy) |
| 0xD05C | CAN_TX_BUSY_CNT | u32 |  |  | sends refused: all 3 TX buffers pending |
| 0xD060 | USB_RX_OK | u32 |  |  | packets accepted on USB CDC |
| 0xD064 | USB_RX_BAD | u32 |  |  | packets rejected on USB CDC (CRC, framing, decoder) |
| 0xD068 | USB_TX | u32 |  |  | answers sent on USB CDC |
| 0xD06C | USB_DROP | u32 |  |  | bytes lost on USB CDC: receive ring full |
| 0xD070 | RS485_RX_OK | u32 |  |  | packets accepted on RS-485 |
| 0xD074 | RS485_RX_BAD | u32 |  |  | packets rejected on RS-485 (CRC, framing, decoder) |
| 0xD078 | RS485_TX | u32 |  |  | answers sent on RS-485 |
| 0xD07C | RS485_DROP | u32 |  |  | bytes lost on RS-485: receive ring full |
| 0xD080 | WD_TRIPS | u32 |  |  | host watchdog trips since reset |
| 0xD084 | M1_FB_AGE | u16 | ms | 65535: never / 65535 or more | time since the last feedback frame |
| 0xD086 | M2_FB_AGE | u16 | ms | 65535: never / 65535 or more | time since the last feedback frame |
| 0xD088 | M3_FB_AGE | u16 | ms | 65535: never / 65535 or more | time since the last feedback frame |
| 0xD08A | M1_STATE | u16 |  |  | state bits |
| 0xD08C | M2_STATE | u16 |  |  | state bits |
| 0xD08E | M3_STATE | u16 |  |  | state bits |
| 0xD090 | SYS_STATE | u16 |  |  | board state bits |
| 0xD092 | M1_ERR | u8 |  | 0 disabled, 1 enabled, 8 overvoltage, 9 undervoltage, 10 overcurrent, 11 MOS overtemperature, 12 coil overtemperature, 13 communication lost, 14 overload, 255 no feedback yet | ERR nibble of the last feedback |
| 0xD093 | M2_ERR | u8 |  | 0 disabled, 1 enabled, 8 overvoltage, 9 undervoltage, 10 overcurrent, 11 MOS overtemperature, 12 coil overtemperature, 13 communication lost, 14 overload, 255 no feedback yet | ERR nibble of the last feedback |
| 0xD094 | M3_ERR | u8 |  | 0 disabled, 1 enabled, 8 overvoltage, 9 undervoltage, 10 overcurrent, 11 MOS overtemperature, 12 coil overtemperature, 13 communication lost, 14 overload, 255 no feedback yet | ERR nibble of the last feedback |
| 0xD095 | M1_T_MOS | u8 | degC |  | driver MOSFET temperature |
| 0xD096 | M2_T_MOS | u8 | degC |  | driver MOSFET temperature |
| 0xD097 | M3_T_MOS | u8 | degC |  | driver MOSFET temperature |
| 0xD098 | M1_T_ROTOR | u8 | degC |  | coil temperature |
| 0xD099 | M2_T_ROTOR | u8 | degC |  | coil temperature |
| 0xD09A | M3_T_ROTOR | u8 | degC |  | coil temperature |
| 0xD09B | CAN_TEC | u8 |  |  | MCP2515 transmit error counter |
| 0xD09C | CAN_REC | u8 |  |  | MCP2515 receive error counter |
| 0xD09D | CAN_EFLG | u8 |  |  | MCP2515 EFLG (last read) |
| 0xD09E | CAN_STATE | u8 |  |  | controller state and self-test result |
| 0xD09F | RESET_FLAGS | u8 |  |  | RCC_CSR[31:24] at start-up |

- M?_STATE: bit 0 ENABLE_REQ, bit 1 ENABLED, bit 2 FAULT, bit 3 FB_STALE, bit 4 FB_SEEN, bit 5 WD_OVERRIDE, bit 6 ENABLING, bit 7 DISABLING, bit 8 MODE_OK, bit 9 MREG_BUSY, bit 10 RANGE_DIFFERS.
- M?_ERR (the motor's own status): 0 disabled, 1 enabled, 8 overvoltage, 9 undervoltage, 10 overcurrent, 11 MOS overtemperature, 12 coil overtemperature, 13 communication lost, 14 overload, 255 no feedback yet.
- SYS_STATE: bit 0 WD_ARMED, bit 1 WD_TRIPPED, bit 2 HOST_SEEN, bit 3 CAN_READY, bit 4 USB_ACTIVE, bit 5 RS485_ACTIVE.
- CAN_STATE: bit 2:0 STATE, bit 6 SELFTEST_RUN, bit 7 SELFTEST_PASS; STATE 0 no MCP2515, 1 error-active (normal), 2 warning (TEC or REC >= 96), 3 error-passive (>= 128), 4 bus-off.

### 5.3 Commands and settings (read-write, 0xD0A0 - 0xD1B7)

| Address | Name | Type | Unit | Values | Meaning |
|---|---|---|---|---|---|
| 0xD0A0 | M1_P_DES | f32 | rad | -3.14 .. 3.14; default 0 | position set point (MIT, POS_VEL) |
| 0xD0A4 | M1_V_DES | f32 | rad/s | -40 .. 40; default 0 | velocity set point (MIT, VEL) or speed limit (POS_VEL) |
| 0xD0A8 | M1_KP | f32 | N.m/rad | 0 .. 500; default 0 | MIT position gain |
| 0xD0AC | M1_KD | f32 | N.m.s/rad | 0 .. 5; default 0 | MIT damping gain |
| 0xD0B0 | M1_T_FF | f32 | N.m | -28 .. 28; default 0 | MIT torque feed-forward |
| 0xD0B4 | M2_P_DES | f32 | rad | -3.14 .. 3.14; default 0 | position set point (MIT, POS_VEL) |
| 0xD0B8 | M2_V_DES | f32 | rad/s | -40 .. 40; default 0 | velocity set point (MIT, VEL) or speed limit (POS_VEL) |
| 0xD0BC | M2_KP | f32 | N.m/rad | 0 .. 500; default 0 | MIT position gain |
| 0xD0C0 | M2_KD | f32 | N.m.s/rad | 0 .. 5; default 0 | MIT damping gain |
| 0xD0C4 | M2_T_FF | f32 | N.m | -28 .. 28; default 0 | MIT torque feed-forward |
| 0xD0C8 | M3_P_DES | f32 | rad | -3.14 .. 3.14; default 0 | position set point (MIT, POS_VEL) |
| 0xD0CC | M3_V_DES | f32 | rad/s | -40 .. 40; default 0 | velocity set point (MIT, VEL) or speed limit (POS_VEL) |
| 0xD0D0 | M3_KP | f32 | N.m/rad | 0 .. 500; default 0 | MIT position gain |
| 0xD0D4 | M3_KD | f32 | N.m.s/rad | 0 .. 5; default 0 | MIT damping gain |
| 0xD0D8 | M3_T_FF | f32 | N.m | -28 .. 28; default 0 | MIT torque feed-forward |
| 0xD0DC | M1_P_MAX | f32 | rad | 0.001 .. 1000; default 3.14 | position mapping range (debugging assistant) |
| 0xD0E0 | M1_V_MAX | f32 | rad/s | 0.001 .. 1000; default 40 | velocity mapping range (debugging assistant) |
| 0xD0E4 | M1_T_MAX | f32 | N.m | 0.001 .. 1000; default 28 | torque mapping range (debugging assistant) |
| 0xD0E8 | M2_P_MAX | f32 | rad | 0.001 .. 1000; default 3.14 | position mapping range (debugging assistant) |
| 0xD0EC | M2_V_MAX | f32 | rad/s | 0.001 .. 1000; default 40 | velocity mapping range (debugging assistant) |
| 0xD0F0 | M2_T_MAX | f32 | N.m | 0.001 .. 1000; default 28 | torque mapping range (debugging assistant) |
| 0xD0F4 | M3_P_MAX | f32 | rad | 0.001 .. 1000; default 3.14 | position mapping range (debugging assistant) |
| 0xD0F8 | M3_V_MAX | f32 | rad/s | 0.001 .. 1000; default 40 | velocity mapping range (debugging assistant) |
| 0xD0FC | M3_T_MAX | f32 | N.m | 0.001 .. 1000; default 28 | torque mapping range (debugging assistant) |
| 0xD100 | WD_DAMP_KD | f32 | N.m.s/rad | 0 .. 5; default 1.0 | kd of the DAMP and HOLD actions |
| 0xD104 | WD_HOLD_KP | f32 | N.m/rad | 0 .. 500; default 20.0 | kp of the HOLD action (MIT) |
| 0xD108 | WD_HOLD_VEL | f32 | rad/s | 0 .. 100; default 1.0 | speed limit of DAMP / HOLD in POS_VEL mode |
| 0xD10C | CMD_RATE | u16 | Hz | 1 .. 1000; default 500 | commands per motor per second |
| 0xD10E | WD_TIMEOUT | u16 | ms | 0 .. 65535; 0: off; default 500 | host silence before WD_ACTION |
| 0xD110 | FB_TIMEOUT | u16 | ms | 5 .. 65535; default 100 | feedback age that flags an enabled motor stale |
| 0xD112 | M1_MASTER_ID | u16 |  | 0 .. 2047; default 0x0000 | feedback frame ID (debugging assistant Master ID) |
| 0xD114 | M2_MASTER_ID | u16 |  | 0 .. 2047; default 0x0002 | feedback frame ID (debugging assistant Master ID) |
| 0xD116 | M3_MASTER_ID | u16 |  | 0 .. 2047; default 0x0004 | feedback frame ID (debugging assistant Master ID) |
| 0xD118 | M1_MODE | u8 |  | 0 off (slot unused), 1 MIT, 2 position-velocity, 3 velocity; default 1 | control mode, set in the motor by the board |
| 0xD119 | M2_MODE | u8 |  | 0 off (slot unused), 1 MIT, 2 position-velocity, 3 velocity; default 1 | control mode, set in the motor by the board |
| 0xD11A | M3_MODE | u8 |  | 0 off (slot unused), 1 MIT, 2 position-velocity, 3 velocity; default 1 | control mode, set in the motor by the board |
| 0xD11B | M1_ENABLE | u8 |  | 0 disable, 1 enable; default 0 | enable request |
| 0xD11C | M2_ENABLE | u8 |  | 0 disable, 1 enable; default 0 | enable request |
| 0xD11D | M3_ENABLE | u8 |  | 0 disable, 1 enable; default 0 | enable request |
| 0xD11E | M1_CAN_ID | u8 |  | 1 .. 255; default 0x0001 | motor CAN ID (debugging assistant) |
| 0xD11F | M2_CAN_ID | u8 |  | 1 .. 255; default 0x0003 | motor CAN ID (debugging assistant) |
| 0xD120 | M3_CAN_ID | u8 |  | 1 .. 255; default 0x0005 | motor CAN ID (debugging assistant) |
| 0xD121 | M1_CMD | u8 |  | 0 none, 1 save zero position, 2 clear error, 3 read the motor registers, 4 save the motor registers in its flash | motor command |
| 0xD122 | M2_CMD | u8 |  | 0 none, 1 save zero position, 2 clear error, 3 read the motor registers, 4 save the motor registers in its flash | motor command |
| 0xD123 | M3_CMD | u8 |  | 0 none, 1 save zero position, 2 clear error, 3 read the motor registers, 4 save the motor registers in its flash | motor command |
| 0xD124 | WD_ACTION | u8 |  | 0 DAMP, 1 DISABLE, 2 HOLD, 3 RESET; default RESET | what the watchdog does on a lost heartbeat (RESET: power-up state) |
| 0xD125 | SLAVE_ID | u8 |  | 1 .. 255; default 1 | EVRe slave address, both ports |
| 0xD126 | ACTION | u8 |  | 0 none, 1 release watchdog override, 2 disable all motors | board action |
| 0xD127 | MREG_COUNT | u8 |  | default 12 | motor registers per joint |
| 0xD128 | M1_ACC | f32 |  | 0 ..  | acceleration of position-velocity and velocity moves (RID 4) |
| 0xD12C | M1_DEC | f32 |  |  | deceleration of position-velocity and velocity moves (RID 5) |
| 0xD130 | M1_MAX_SPD | f32 |  | 0 ..  | speed limit of the motor's own loops (RID 6) |
| 0xD134 | M1_KP_ASR | f32 |  | 0 ..  | the motor's speed loop P gain (RID 25) |
| 0xD138 | M1_KI_ASR | f32 |  | 0 ..  | the motor's speed loop I gain (RID 26) |
| 0xD13C | M1_KP_APR | f32 |  | 0 ..  | the motor's position loop P gain (RID 27) |
| 0xD140 | M1_KI_APR | f32 |  | 0 ..  | the motor's position loop I gain (RID 28) |
| 0xD144 | M1_CAN_TIMEOUT | u32 |  | 0: off | the motor's CAN timeout (RID 9) |
| 0xD148 | M1_MOTOR_P_MAX | f32 | rad |  | the motor's own P_MAX (read only) |
| 0xD14C | M1_MOTOR_V_MAX | f32 | rad/s |  | the motor's own V_MAX (read only) |
| 0xD150 | M1_MOTOR_T_MAX | f32 | N.m |  | the motor's own T_MAX (read only) |
| 0xD154 | M1_MREG_KNOWN | u16 |  |  | which motor registers have been read |
| 0xD156 | M1_MOTOR_MODE | u8 |  | 0 not known, 1 MIT, 2 position-velocity, 3 velocity | the motor's control mode, as it reports it |
| 0xD157 | M1_MREG_BUSY | u8 |  | 0 idle, 1 busy | motor register traffic |
| 0xD158 | M2_ACC | f32 |  | 0 ..  | acceleration of position-velocity and velocity moves (RID 4) |
| 0xD15C | M2_DEC | f32 |  |  | deceleration of position-velocity and velocity moves (RID 5) |
| 0xD160 | M2_MAX_SPD | f32 |  | 0 ..  | speed limit of the motor's own loops (RID 6) |
| 0xD164 | M2_KP_ASR | f32 |  | 0 ..  | the motor's speed loop P gain (RID 25) |
| 0xD168 | M2_KI_ASR | f32 |  | 0 ..  | the motor's speed loop I gain (RID 26) |
| 0xD16C | M2_KP_APR | f32 |  | 0 ..  | the motor's position loop P gain (RID 27) |
| 0xD170 | M2_KI_APR | f32 |  | 0 ..  | the motor's position loop I gain (RID 28) |
| 0xD174 | M2_CAN_TIMEOUT | u32 |  | 0: off | the motor's CAN timeout (RID 9) |
| 0xD178 | M2_MOTOR_P_MAX | f32 | rad |  | the motor's own P_MAX (read only) |
| 0xD17C | M2_MOTOR_V_MAX | f32 | rad/s |  | the motor's own V_MAX (read only) |
| 0xD180 | M2_MOTOR_T_MAX | f32 | N.m |  | the motor's own T_MAX (read only) |
| 0xD184 | M2_MREG_KNOWN | u16 |  |  | which motor registers have been read |
| 0xD186 | M2_MOTOR_MODE | u8 |  | 0 not known, 1 MIT, 2 position-velocity, 3 velocity | the motor's control mode, as it reports it |
| 0xD187 | M2_MREG_BUSY | u8 |  | 0 idle, 1 busy | motor register traffic |
| 0xD188 | M3_ACC | f32 |  | 0 ..  | acceleration of position-velocity and velocity moves (RID 4) |
| 0xD18C | M3_DEC | f32 |  |  | deceleration of position-velocity and velocity moves (RID 5) |
| 0xD190 | M3_MAX_SPD | f32 |  | 0 ..  | speed limit of the motor's own loops (RID 6) |
| 0xD194 | M3_KP_ASR | f32 |  | 0 ..  | the motor's speed loop P gain (RID 25) |
| 0xD198 | M3_KI_ASR | f32 |  | 0 ..  | the motor's speed loop I gain (RID 26) |
| 0xD19C | M3_KP_APR | f32 |  | 0 ..  | the motor's position loop P gain (RID 27) |
| 0xD1A0 | M3_KI_APR | f32 |  | 0 ..  | the motor's position loop I gain (RID 28) |
| 0xD1A4 | M3_CAN_TIMEOUT | u32 |  | 0: off | the motor's CAN timeout (RID 9) |
| 0xD1A8 | M3_MOTOR_P_MAX | f32 | rad |  | the motor's own P_MAX (read only) |
| 0xD1AC | M3_MOTOR_V_MAX | f32 | rad/s |  | the motor's own V_MAX (read only) |
| 0xD1B0 | M3_MOTOR_T_MAX | f32 | N.m |  | the motor's own T_MAX (read only) |
| 0xD1B4 | M3_MREG_KNOWN | u16 |  |  | which motor registers have been read |
| 0xD1B6 | M3_MOTOR_MODE | u8 |  | 0 not known, 1 MIT, 2 position-velocity, 3 velocity | the motor's control mode, as it reports it |
| 0xD1B7 | M3_MREG_BUSY | u8 |  | 0 idle, 1 busy | motor register traffic |

Writes are requests: the board checks every value. A value out of range is clamped and reads back clamped.
A refused write (for example M1_MODE while joint 1 is enabled) reads back unchanged and queues message
0x5m (a joint's register) or 0x06 (a board register) if messages are on. **Read back what matters.**

The command block of all three joints is contiguous: M1_P_DES .. M3_T_FF, 0xD0A0 - 0xD0DB,
60 bytes, 15 floats in the order P_DES, V_DES, KP, KD, T_FF for joint 1, then 2, then 3. One WRITE sets all
three joints at once.

## 6. Rules the GUI must follow

**6.1 The heartbeat.** Once your GUI has written anything, the board watches it. Every packet the board
accepts is a heartbeat, reads included. If nothing arrives for WD_TIMEOUT (500 ms), the board does a
**soft reset to its power-up state** (WD_ACTION 3 RESET, the owner's choice):

- every joint is disabled: **the arm drops under gravity**;
- CONFIG becomes 0 (AUTO_SEND and messages off), the set points and gains become 0, CMD_RATE, FB_TIMEOUT,
  WD_TIMEOUT, WD_ACTION and SLAVE_ID return to their defaults (the joints' IDs and ranges stay);
- WD_TRIPS (0xD080) counts up by one; USB stays connected.

So: **send something at least every 100 ms while connected** (polling the state does it), and after a gap
check WD_TRIPS: if it went up, everything you had set is gone and must be set again. Never pause the
communication thread while a joint is enabled (a modal dialog, a breakpoint, a long file save).

**6.2 Power-up.** Every joint starts disabled, with all set points 0. Nothing moves until the GUI enables a
joint. The board sends nothing to a disabled motor except what the GUI asks (disable, save zero, clear
error).

**6.3 Enabling a joint and moving it** (the sequence `Tools/Bench/arm_move_test.py` follows):

1. Read M?_ERR: it must be 0 ("disabled": the motor is there and healthy). 255 means no feedback yet: write
   ACTION = 2 once (disable all) to make the motors answer, then read again.
2. Read M?_POS. Write P_DES = that position, V_DES = 0, KP = 0, KD = 1.0, T_FF = 0. (On enable the motor
   gets these at once: with KP 0 it only damps, it cannot jump.)
3. Write M?_ENABLE = 1. Wait until M?_STATE bit ENABLED is set (normally a few ms). If it is not set within
   1 s the board gives up, ENABLE drops back to 0 and message 0x4m is queued.
4. Raise KP to its working value in a few steps (0.5 s), still holding P_DES at the present position.
5. Move by changing P_DES in small steps, a ramp (the bench used 20 deg/s, a step every 20 ms). Never jump
   P_DES far from POS with a high KP: the joint would move at full torque.
6. Watch on every poll: M?_ERR must stay 1, |P_DES - POS| and |TORQUE| within your limits, FB_AGE small.
   Out of limits: disable (ACTION = 2).
7. To stop: lower KP to 0, then write M?_ENABLE = 0. The arm then hangs on the gearboxes only.

**6.4 Changing the control mode and the motors' own settings (r5).** The board sets the motors itself;
Damiao's debugging assistant is not needed.

1. Write M?_MODE (1 MIT, 2 position-velocity, 3 velocity) while the joint is disabled (M?_ERR = 0). The board
   writes the motor's own CTRL_MODE over CAN and waits for the motor to confirm it. If the motor does not take
   it, M?_MODE goes back to the old value and message 0x5m is queued. M?_MOTOR_MODE shows what the motor reports.
   A write while the joint is enabled is refused and reads back unchanged.
2. The mode is not saved in the motor: a motor that loses power comes back in its stored mode (MIT). That is
   handled: before every enable that follows a disable, the board reads CTRL_MODE and the motor's P/V/T_MAX,
   writes CTRL_MODE again if it differs, and writes again every motor register your app has written. It
   refuses the enable if the motor's P/V/T_MAX differ from the board's (message 0x7m: positions would be
   scaled wrong) or if the motor does not answer (message 0x6m). This takes a few ms; M?_STATE bit MODE_OK says
   it is done.
3. The motor registers per joint (section 5.3, group "Motor m registers"): CAN_TIMEOUT, ACC, DEC, MAX_SPD and
   the motor's own loop gains KP_ASR, KI_ASR, KP_APR, KI_APR are written to the motor while the joint is
   disabled; they read back the motor's value once it has answered. DEC is negative in Damiao's motors
   (all three read -2.0 next to ACC 2.0): write it negative; the board refuses other negative values. MOTOR_P_MAX / V_MAX / T_MAX and
   MOTOR_MODE are what the motor reports (writes ignored). M?_CMD = 3 reads them all from the motor
   (M?_MREG_KNOWN shows which have come); M?_CMD = 4 saves them in the motor's flash (disabled only, never by
   itself). Simplest: write the ones you need on every Connect.
4. Before enabling in the new mode:
   - position-velocity: P_DES = the present POS and V_DES small (V_DES is the speed limit of the move).
     P_DES is a target the motor drives to at once; there is no KP = 0 soft start as in MIT.
   - velocity: V_DES = 0, or the joint starts turning as soon as it is enabled.
5. KP, KD and T_FF act only in MIT. In the other two modes the motor uses ACC, DEC, MAX_SPD and its own gains.
6. Only MIT has run on the real motors so far. The first time in another mode, try a small move with someone at
   the arm.

**6.5 Emergency stop button:** write ACTION = 2 (disable all motors), WRITE_ACK, then check that every
M?_ENABLE reads 0. Remember that disabled joints do not hold the arm.

**6.6 Faults.** A motor fault (M?_ERR 8..14: over-/under-voltage, overcurrent, MOSFET or coil
overtemperature, communication lost, overload) drops ENABLE by itself and the board sends a disable
(message 0x1m). A motor that disables itself (ERR 0 while enabled) is never re-enabled behind your back
(message 0x3m). Show the fault, let the user clear it: M?_CMD = 2 (clear error), then enable again from
step 1. FB_STALE in M?_STATE (no answer for FB_TIMEOUT, 100 ms) means the motor stopped answering.

**6.7 Settings are not stored.** Everything you write lives in RAM: a power cycle, a reset or a heartbeat
loss brings back the defaults. The GUI owns its settings and writes them after every connect.

**6.8 The motors' own CAN timeout.** It is off (0) in all three motors today: if the board itself stopped, an
enabled motor would keep its last command. Since r5 your app can set it: M?_CAN_TIMEOUT, written on every
Connect (the board puts it back before every enable). Its unit is still to be confirmed on the bench; until
then do not leave enabled joints unattended.

## 7. Reading fast: AUTO_SEND (USB only)

Polling the whole bank at 100 Hz works. For more, let the board push its state:

- Write CONFIG = 0x0008 | (prescaler << 8). The rate is 8000 / (prescaler + 1) Hz; the board makes 1000,
  500, 250, 200, 100, 50 and 40 Hz exactly (prescaler 7, 15, 31, 39, 79, 159, 199; 0 means 100 Hz).
- The board then sends, by itself, READ_RESP frames of the read-only state: function 0xAB, offset 0xD000,
  count 160, 170 bytes. Recognise them by exactly that header; the answers to your own requests still come
  in between, in order.
- AUTO_SEND is not a heartbeat (it goes the other way): keep sending a request at least every 100 ms, for
  example a read of CONFIG. On a heartbeat loss AUTO_SEND stops with the soft reset.
- Writing CONFIG = 0 stops it. Set from RS-485 it is refused.

## 8. Updating the firmware from the GUI (optional)

1. Disable all joints (ACTION = 2): the board refuses DFU while any joint is enabled (message 0x02).
2. Write CONFIG = 0x0010 (DFU). The board answers, then restarts as the STM32 USB bootloader (0483:DF11).
3. Flash: `STM32_Programmer_CLI -c port=USB1 -d <firmware.bin> 0x08000000 -v -s 0x08000000`. The board starts
   the new firmware by itself (no button) and comes back as 1209:0004.

## 9. Checklist for the first connection

- [ ] Open the port found by USB ID 1209:0004; read 0xA000: DEVICE_ID 0x2004.
- [ ] Read the whole bank (one READ of 440 bytes at 0xD000) and decode it with section 5.
- [ ] CAN_STATE.SELFTEST_PASS = 1 and SYS_STATE.CAN_READY = 1.
- [ ] ACTION = 2 once: M1..M3_ERR become 0 ("disabled") and M?_POS show the joints' positions.
- [ ] Your poll keeps WD_TRIPS constant (no gap over 500 ms after your first write).
- [ ] Enable and move only with someone at the arm, joint by joint, small moves first (section 6.3).
