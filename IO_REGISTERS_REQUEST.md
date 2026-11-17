# Request: I/O registers on the 3DOF Arm Driver (STM32F401)

> **Status 2026-11-11:** done in firmware 1.3.0.0 (r6). GPIO_OUT 0xD1B8 (u8: PB10, PB12-PB15) and
> GPIO_IN 0xD1B9 (u8: PA9, PA10, PA15), all outputs low at power-up and on a heartbeat loss. The app
> uses them (settings.json "io"); the gripper is on PB10. Still open: an alarm output and J4. The text
> below is the original request.

Based on firmware 1.2.1.0 (r5.1). Its bank is 0xD000-0xD1B7, 440 bytes (`GUI_INTEGRATION.md` and
`Docs/robox_arm_map.json`). It has no digital I/O, alarm or J4 registers yet.

The PC app's Sequence tab now has these steps again, as in the old Arduino version:
- set a digital output (DO);
- IF / WHILE on a digital input (DI), then set a DO, move the arm, or switch the alarm;
- an end effector: a gripper (open/closed) or a suction cup (off/on), with an optional J4 angle.

The gripper or suction cup is always driven by pin **D10**, and D10 is used for nothing else.
D10 goes to the gripper's control input: high = closed / on, low = open / off. It is bit 9 of
IO_DO (DO 10), so the end effector needs no registers of its own.

The app runs all the logic itself: IF/WHILE, waiting and timing. The board only needs to expose the
registers below in the same EVRe bank. They are read with 0xAA and written with 0xEB, the same as the
other registers.

## Required: every pin low

Every output must be **low**:
- at power-up;
- after any reset;
- when the host watchdog fires (WD_ACTION RESET, the power-up state).

That means IO_DO = 0 and IO_ALARM = 0. The pins must also stay low while the MCU boots, before the
firmware sets them up; use pull-down resistors if needed. This is the owner's decision.

When the PC stops talking to the board, whatever the gripper or suction cup holds is therefore
released.

## Suggested registers

Put them right after M3_MREG_BUSY. The bank then grows to 0xD000-0xD1C3 (452 bytes), and one read
still covers everything.

The app reads every address from its settings file (`settings.json` → `io.reg_*`), so other addresses
work too. Please send the final addresses, the channel counts and the firmware version that has them.

| Address | Name | Type | Access | Values | Meaning |
|---|---|---|---|---|---|
| 0xD1B8 | IO_DO | u16 | rw | default 0 (all low) | Digital outputs: bit n-1 = DO n, 1 = high. Bit 9 = D10, the gripper. The app reads, changes one bit, writes back. |
| 0xD1BA | IO_DI | u16 | ro | | Digital inputs: bit n-1 = DI n, 1 = high, debounced. |
| 0xD1BC | IO_ALARM | u8 | rw | 0 off, 1 on; default 0 | Alarm (buzzer). |
| 0xD1BD | (spare) | 3 bytes | | | Padding, so J4_ANGLE is 4-byte aligned. |
| 0xD1C0 | J4_ANGLE | f32 | rw | degrees; default 0 | J4 (wrist) angle. |

The app assumes up to 8 general DO and 8 DI channels (bits 0-7), plus D10 (bit 9) for the gripper.
Please give the real counts and the Blackpill pins (and which STM32 pin D10 is), so the app and the
wiring match.

For `Docs/robox_arm_map.json` (format evre-map/1):

```json
{"addr": "0xD1B8", "name": "IO_DO", "type": "u16", "format": "hex", "default": 0, "danger": true, "fields": [{"name": "DO1", "bits": "0"}, {"name": "DO2", "bits": "1"}, {"name": "DO3", "bits": "2"}, {"name": "DO4", "bits": "3"}, {"name": "DO5", "bits": "4"}, {"name": "DO6", "bits": "5"}, {"name": "DO7", "bits": "6"}, {"name": "DO8", "bits": "7"}, {"name": "D10_GRIPPER", "bits": "9"}], "notes": "All low at power-up, on any reset and on a host watchdog trip. Bit 9 (D10) drives the gripper / suction cup: high = closed / on.", "access": "rw", "group": "I/O", "desc": "digital outputs, bit n-1 = DO n"},
{"addr": "0xD1BA", "name": "IO_DI", "type": "u16", "format": "hex", "fields": [{"name": "DI1", "bits": "0"}, {"name": "DI2", "bits": "1"}, {"name": "DI3", "bits": "2"}, {"name": "DI4", "bits": "3"}, {"name": "DI5", "bits": "4"}, {"name": "DI6", "bits": "5"}, {"name": "DI7", "bits": "6"}, {"name": "DI8", "bits": "7"}], "access": "ro", "group": "I/O", "desc": "digital inputs (debounced), bit n-1 = DI n"},
{"addr": "0xD1BC", "name": "IO_ALARM", "type": "u8", "enum": {"0": "off", "1": "on"}, "default": 0, "notes": "Off at power-up, on any reset and on a host watchdog trip.", "access": "rw", "group": "I/O", "desc": "alarm (buzzer)"},
{"addr": "0xD1C0", "name": "J4_ANGLE", "type": "f32", "unit": "deg", "default": 0, "decimals": 1, "danger": true, "access": "rw", "group": "End effector", "desc": "J4 (wrist) angle"}
```

## Questions

1. **Output hardware.** Do the outputs drive a load directly at 3.3 V logic, or through a driver or
   relay? A suction pump or valve needs a driver. Which input voltage do the DI pins accept: 3.3 V, or
   5 V tolerant?
2. **J4.** Is J4 a hobby servo (PWM) or a fourth CAN motor? What is its angle range?
