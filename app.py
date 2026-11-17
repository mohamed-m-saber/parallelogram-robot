#!/usr/bin/env python3
"""
Parallelogram drawing arm — the server behind dashboard.html and feedback.html.
Start it with robot_arm.py (the desktop app: also opens the dashboard) or `python3 app.py`.

Three Damiao DM-J4340 motors (J1 base, J2 shoulder, J3 forearm) on the Robox 3DOF Arm
Driver board (USB, EVRe registers — GUI_INTEGRATION(2).md, firmware 1.2.1.0 or newer;
the Sequence tab's inputs/outputs need 1.3.0.0, GPIO_OUT / GPIO_IN).
The motors run in Position mode: the PC streams joint targets, the board forwards them
over CAN and reports the encoders back. The board is found by its USB ID and connected by
itself (also after it was unplugged); the motors stay off until HOME.

Every tunable value is in settings.json (next to this file, or the file named by
$ROBOT_SETTINGS). The dashboard's Apply buttons save the drawing corrections, motor
ramps and motor gains back into it.
"""
from flask import Flask, request, jsonify, send_from_directory
from flask_cors import CORS
import math, os, re, json, shutil, struct, threading, time, logging, hashlib, hmac, secrets, functools, sys
import numpy as np
import serial, serial.tools.list_ports
from shapely.geometry import Polygon as _Polygon, Point as _Point

app = Flask(__name__)
CORS(app)

# ══════════════════════════════════════════════════════════════════════════════
#  SETTINGS (settings.json)
# ══════════════════════════════════════════════════════════════════════════════
HERE = os.path.dirname(os.path.abspath(__file__))       # every file is kept next to this one
SETTINGS_FILE = os.environ.get("ROBOT_SETTINGS", os.path.join(HERE, "settings.json"))
with open(SETTINGS_FILE, encoding="utf-8") as _f:
    SETTINGS = json.load(_f)
ROBOT, MOTION, DRAW, MOTORS, TUNING, APP = (SETTINGS[k] for k in
                                            ("robot", "motion", "drawing", "motors", "gain_tuning", "app"))
SERVER_PORT, BOARD_PORT = APP["server_port"], APP["board_port"]
UNLOCK_KEY = secrets.token_hex(16)    # given to a dashboard that knows the Motor settings password

# Arm geometry (cm) and limits (deg). The IK solves for the wrist pivot; the pen tip hangs
# off it at a fixed, always-level offset (TOOL_DR outwards, TOOL_DZ up).
L1, L2, H_BASE = ROBOT["link1_cm"], ROBOT["link2_cm"], ROBOT["base_height_cm"]
TOOL_DR, TOOL_DZ = ROBOT["tool_out_cm"], ROBOT["tool_dz_cm"]
JOINT_LIMITS = {k: tuple(v) for k, v in ROBOT["joint_limits_deg"].items()}
J3_MINUS_J2_MAX = ROBOT["j3_minus_j2_max_deg"]          # parallelogram coupling: J3 ≤ J2 + this
MOTOR_DIR = tuple(ROBOT["motor_dir"])                   # joint angle → motor angle sign
# Paper level: spots where the pen tip touched the paper, as the arm's own X, Y, Z (cm,
# world, uncorrected). The pen then follows the paper (see _paper_dz).
# Inputs/outputs on the arm driver board (Sequence tab: digital outputs, IF/WHILE on inputs,
# alarm, end effector, J4). Register addresses come from settings.json "io"; empty = this
# board firmware has no such register yet, and those steps are refused before anything moves.
IO = SETTINGS.get("io", {})
# Pin names, one per register bit (bit 0 first). Channel n = bit n-1.
IO_DO_PINS = [str(p) for p in IO.get("do_pins") or [f"DO {i + 1}" for i in range(int(IO.get("do_count", 8)))]]
IO_DI_PINS = [str(p) for p in IO.get("di_pins") or [f"DI {i + 1}" for i in range(int(IO.get("di_count", 8)))]]
IO_DO_COUNT, IO_DI_COUNT = len(IO_DO_PINS), len(IO_DI_PINS)
IO_REG_FMT = "<H" if int(IO.get("reg_bytes", 1)) == 2 else "<B"   # GPIO_OUT / GPIO_IN: u8 (fw 1.3.0.0)
IO_REG_N = struct.calcsize(IO_REG_FMT)
IO_POLL_S = float(IO.get("while_poll_s", 0.02))     # WHILE: how often the input is read
# Sequence tab, Approach button: Record Position records above / at / above the point.
APPROACH_CM = float(SETTINGS.get("sequence", {}).get("approach_cm", 4.0))
# Sequence tab, Delay button: every recorded step gets a delay step of this length after it.
AUTO_DELAY_MS = float(SETTINGS.get("sequence", {}).get("auto_delay_ms", 500))
_g = IO.get("gripper_pin", "PB10")                  # gripper / suction cup only, never a normal DO
IO_GRIPPER_PIN = IO_DO_PINS.index(str(_g)) + 1 if str(_g) in IO_DO_PINS else int(_g) if str(_g).isdigit() else 1

PAPER_POINTS = ([[float(v) for v in p] if p else None for p in ROBOT.get("paper_points_cm", [])]
                + [None] * 4)[:4]                           # 4 slots, None = not measured
PAPER_SAME_SPOT_CM = ROBOT.get("paper_same_spot_cm", 1.5)   # refuse a point this close to another one
PAPER_MAX_DIFF_CM = ROBOT.get("paper_max_diff_cm", 1.5)     # refuse a point this far above/below the others
PAPER_STRENGTH = ROBOT.get("paper_level_strength", 1.0)     # 1 = follow the spots fully, 0.5 = half, 0 = off

# Motion planner and arrival
TOOL_SPEED, TOOL_ACCEL, TOOL_DECEL = MOTION["tool_speed_cm_s"], MOTION["tool_accel_cm_s2"], MOTION["tool_decel_cm_s2"]
JUNCTION_DEV, CORNER_STOP_DEG, WP_RATE_HZ = MOTION["junction_dev_cm"], MOTION["corner_stop_deg"], MOTION["waypoint_rate_hz"]
VEL_HEADROOM, VEL_MIN, VEL_MAX = MOTION["vel_headroom"], MOTION["vel_min_rad_s"], MOTION["vel_max_rad_s"]
FIXED_VEL, HOME_VEL = MOTION["joint_speed_rad_s"], MOTION["home_speed_rad_s"]
ARRIVE_TOL_DEG, ARRIVE_TIMEOUT = MOTION["arrive_tol_deg"], MOTION["arrive_timeout_s"]
SETTLE_TOL_DEG, SETTLE_STILL_DEG = MOTION["settle_tol_deg"], MOTION["settle_still_deg"]
SETTLE_STILL_S, SETTLE_MAX_S = MOTION["settle_still_s"], MOTION["settle_max_s"]
PATH_CHECK_STEP, JOG_MARGIN = MOTION["path_check_step_cm"], MOTION["jog_margin_cm"]
APPROACH_DIP_TOL = MOTION["approach_dip_tol_cm"]

# Drawing corrections for the slack between motors and pen (changed from the dashboard)
RADIAL_BACKLASH_MM, SIDE_PLAY_MM, LAG_COMP_S = DRAW["play_mm"], DRAW["side_play_mm"], DRAW["lag_s"]
SIDE_REF_CM, PLAY_SWITCH_S = DRAW["side_ref_cm"], DRAW["play_switch_s"]
LAG_COMP_MAX_DEG, LAG_COMP_FADE = DRAW["lag_max_deg"], tuple(DRAW["lag_fade_cm_s"])
RADIAL_REVERSE_MM, RADIAL_FLIP_MM = DRAW["reverse_mm"], DRAW["flip_mm"]
JOINT_LEAD_S, JOINT_LEAD_MAX_DEG = list(DRAW["joint_lead_s"]), DRAW["joint_lead_max_deg"]
CLOSE_BLEND_MM = float(DRAW.get("close_blend_mm", 2.0))   # closed strokes: last mm bent onto the start

# Motors: the motors' own ramps and loop gains (written when the board connects) and safety
POS_ACC, POS_DEC, RAMP_MAX = MOTORS["acc"], MOTORS["dec"], MOTORS["ramp_max"]
MOTOR_GAINS = list(MOTORS["gains"] or [None, None, None])
MOTOR_CAN_TIMEOUT, MAX_TORQUE = MOTORS["can_timeout"], MOTORS["max_torque_nm"]
GAIN_MAX_STEP, GAIN_FIRST_KI_APR = TUNING["max_step_factor"], TUNING["first_ki_apr_share"]
GAIN_STEP_MAX_DEG, GAIN_STEP_HOLD_S = TUNING["step_max_deg"], TUNING["step_hold_s"]
GAIN_STEP_VEL, GAIN_STEP_RUNAWAY_DEG = TUNING["step_speed_rad_s"], TUNING["runaway_deg"]


def _save_settings():
    """Writes the values changed from the dashboard back to settings.json."""
    DRAW.update(play_mm=RADIAL_BACKLASH_MM, side_play_mm=SIDE_PLAY_MM, lag_s=LAG_COMP_S,
                joint_lead_s=JOINT_LEAD_S)
    MOTORS.update(acc=POS_ACC, dec=POS_DEC, gains=MOTOR_GAINS)
    ROBOT["paper_points_cm"] = [[round(v, 3) for v in p] if p else None for p in PAPER_POINTS]
    ROBOT["paper_level_strength"] = PAPER_STRENGTH
    text = json.dumps(SETTINGS, indent=2, ensure_ascii=False)
    text = re.sub(r"\[\s+([-\d.eE,\s]+?)\s+\]",          # lists of numbers on one line
                  lambda m: "[" + ", ".join(v.strip() for v in m.group(1).split(",")) + "]", text)
    try:
        with open(SETTINGS_FILE, "w", encoding="utf-8") as f:
            f.write(text + "\n")
    except Exception as e:
        log(f"⚠️ Could not save {SETTINGS_FILE}: {e}")


# Files written while running (in the folder app.py is started from)
LOG_FILE = os.path.join(HERE, "robot_log.txt")      # every log line, with the time
TRACK_FILE = os.path.join(HERE, "track.csv")        # each sequence: commanded vs measured joints
TRACK_DIR = os.path.join(HERE, "tracks")            # (+ a dated copy of each)
GAIN_STEP_FILE = os.path.join(HERE, "gain_step.csv")          # the last step test, every sample
GAIN_LOG_FILE = os.path.join(HERE, "gain_tuning_log.csv")     # one line per step test, with its gains

# State. current_pos is the pen tip in WORLD space (cm); the dashboard works in USER
# space: world = user + offset (offset set by "Calibrate to Zero").
current_pos = [0.0, 0.0, 0.0]
x_offset = y_offset = z_offset = 0.0
logs = []
robot_motion_lock = threading.Lock()
abort_motion = threading.Event()                    # set by STOP, cleared by the next move
motion_progress = {"running": False, "xyz": None}   # commanded tip while a sequence runs (/progress)
_track_rows = []

# ══════════════════════════════════════════════════════════════════════════════
#  LOGGING
# ══════════════════════════════════════════════════════════════════════════════


def log(msg):
    logs.append(msg)
    try:
        with open(LOG_FILE, "a", encoding="utf-8") as f:
            f.write(time.strftime("%H:%M:%S ") + str(msg) + "\n")
    except Exception:
        pass   # logging must never break motion


def pop_logs():
    out = logs[:]
    logs.clear()
    return out


# ══════════════════════════════════════════════════════════════════════════════
#  MOTOR BUS — Robox 3DOF Arm Driver board (EVRe registers over USB)
#
#  The PC never talks CAN. It writes set points into the board's registers and the
#  board sends them to the motors; the motors' answers come back as registers. A
#  background thread reads the state every POLL_PERIOD — that is also the heartbeat:
#  after 500 ms of silence the board resets and every joint goes limp.
#  Joint angle (deg, as calcIK) → motor angle (rad) = deg × π/180 × MOTOR_DIR.
# ══════════════════════════════════════════════════════════════════════════════
BOARD_VID, BOARD_PID = 0x1209, 0x0004   # find the board by USB ID, not by port name
BOARD_DEVICE_ID = 0x2004
SLAVE_ID      = 1
POLL_PERIOD   = 0.01                    # s — state read + heartbeat (board watchdog: 500 ms)
REQ_TIMEOUT   = 0.1                     # s per request
R_DEVICE_ID   = 0xA000
R_STATE, STATE_LEN = 0xD000, 160        # read-only state
BANK_LEN      = 440                     # 0xD000-0xD1B7: state, commands, settings, motor registers
R_CMD         = 0xD0A0                  # P_DES, V_DES, KP, KD, T_FF × 3 joints (15 floats)
R_MODE, R_ENABLE, R_ACTION = 0xD118, 0xD11B, 0xD126
R_CONFIG, R_MSG_CNT, R_MSG_BUF = 0xA004, 0xA006, 0xA007
R_MOTOR_CMD   = 0xD121                  # + joint: 1 save zero, 2 clear error, 3 read the motor registers
R_MREG, MREG_LEN = 0xD128, 0x30         # per joint: the motor's own registers
MREG_FMT      = "<7fI3fHBB"             # ACC DEC MAX_SPD KP_ASR KI_ASR KP_APR KI_APR, CAN_TIMEOUT,
                                        # MOTOR_P/V/T_MAX, MREG_KNOWN, MOTOR_MODE, MREG_BUSY
GAIN_KEYS     = ("kp_asr", "ki_asr", "kp_apr", "ki_apr")
GAIN_OFFSET   = {"kp_asr": 0x0C, "ki_asr": 0x10, "kp_apr": 0x14, "ki_apr": 0x18}
CONFIG_MSG    = 0x0004                  # CONFIG: messages on (refusal reasons), AUTO_SEND off
FW_MREG       = (1, 2, 1, 0)            # first firmware that sets the motors' mode and registers
POSITION_MODE = 2                       # M?_MODE: 1 MIT, 2 position-velocity, 3 velocity
ST_ENABLED    = 0x02                    # M?_STATE bits
ST_FB_STALE   = 0x08                    # no feedback for 100 ms
ST_RANGE_DIFFERS = 0x400                # the motor's P/V/T_MAX differ from the board's
BOARD_MSG_TEXT = {1: "host watchdog fired", 2: "DFU refused", 3: "SYS_RESET refused", 4: "CAN bus-off",
                  5: "CAN error passive", 6: "a board setting was refused"}          # message codes < 0x10
MOTOR_MSG_TEXT = {1: "fault reported", 2: "feedback lost", 3: "motor disabled itself", 4: "enable failed",
                  5: "a write was refused", 6: "motor register got no answer",
                  7: "P/V/T_MAX differ from the board's, enable refused"}          # code 0xKm: K, joint m
MOTOR_MODE_TEXT = {0: "not known", 1: "MIT", 2: "position-velocity", 3: "velocity"}
ERR_TEXT = {0: "disabled", 1: "enabled", 8: "over-voltage", 9: "under-voltage", 10: "over-current",
            11: "MOSFET over-temperature", 12: "coil over-temperature", 13: "communication lost",
            14: "overload", 255: "no feedback yet"}

bus = None                         # _Board while connected
motors = []                        # _Joint per joint (latest state from the board)
bus_lock = threading.RLock()
estop = True                       # motors off (start, STOP, a fault): moves refused until HOME
_wd_trips = None                   # board watchdog count at connect
_expect_enabled = False            # True while the joints should be enabled
_reopen = False                    # the board reset itself: close it, the watcher connects again
_quitting = False                  # Quit pressed: the watcher stops connecting
board_status = {"text": "Looking for the arm driver board…"}   # shown while not connected


def _crc16(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
    return crc ^ 0xFFFF


class _Board:
    """EVRe master: one request at a time, each waits for its answer."""
    def __init__(self, port):
        self.port = port
        excl = {"exclusive": True} if os.name == "posix" else {}   # Windows ports are exclusive anyway
        self.ser = serial.Serial(port, 115200, timeout=REQ_TIMEOUT, write_timeout=0.5, **excl)
        self.ser.reset_input_buffer()

    def _request(self, fn, addr, count, data=b""):
        frame = bytes([0x7B, SLAVE_ID, fn]) + struct.pack("<HH", addr, count) + data
        frame += struct.pack("<H", _crc16(frame)) + b"\x7D"
        with bus_lock:
            self.ser.reset_input_buffer()             # drop anything stale (a late answer)
            self.ser.write(frame)
            t0 = time.monotonic()
            while time.monotonic() - t0 < REQ_TIMEOUT:
                b = self.ser.read(1)
                if b != b"\x7B":
                    continue
                head = self.ser.read(6)
                if len(head) < 6:
                    break
                rfn = head[1]
                n = struct.unpack("<H", head[4:6])[0] if rfn == 0xAB else (1 if rfn == 0xEE else 0)
                rest = self.ser.read(n + 3)
                pkt = b"\x7B" + head + rest
                if len(rest) < n + 3 or pkt[-1] != 0x7D or \
                        _crc16(pkt[:-3]) != struct.unpack("<H", pkt[-3:-1])[0]:
                    continue
                if rfn == 0xEE:
                    raise RuntimeError(f"Board refused request at 0x{addr:04X} (error {pkt[7]})")
                if head[0] != SLAVE_ID:
                    continue
                if fn == 0xAA and rfn == 0xAB and struct.unpack("<HH", head[2:6]) == (addr, count):
                    return pkt[7:7 + n]
                if fn == 0xEB and rfn == 0xEC and struct.unpack("<HH", head[2:6]) == (addr, count):
                    return pkt[7:7 + n]
            raise RuntimeError("No answer from the arm driver board")

    def read(self, addr, n):
        return self._request(0xAA, addr, n)

    def write(self, addr, data):
        self._request(0xEB, addr, len(data), bytes(data))

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass


class _Joint:
    """Latest state of one joint, as the board reports it (motor frame)."""
    def __init__(self):
        self.pos = self.vel = self.tau = 0.0
        self.err, self.state, self.fb_age, self.mode = 255, 0, 65535, 0
        self.t_mos = self.t_rotor = 0


def _board_messages():
    """Reads and clears the board's message queue (guide 5.1); returns readable texts."""
    try:
        n = bus.read(R_MSG_CNT, 1)[0]
        if not n:
            return []
        codes = bus.read(R_MSG_BUF, n)
        bus.write(R_MSG_CNT, [0])
    except Exception:
        return []
    out = []
    for c in codes:
        if c >= 0x10:
            out.append(f"J{c & 0x0F}: {MOTOR_MSG_TEXT.get(c >> 4, hex(c))}")
        else:
            out.append(BOARD_MSG_TEXT.get(c, hex(c)))
    return out


def _why():
    m = _board_messages()
    return f" (board: {'; '.join(m)})" if m else ""


def _read_mregs(j):
    """The motor's own registers as the board last read them (r5), as a dict."""
    v = struct.unpack(MREG_FMT, bus.read(R_MREG + MREG_LEN * j, MREG_LEN))
    keys = ("acc", "dec", "max_spd", "kp_asr", "ki_asr", "kp_apr", "ki_apr", "can_timeout",
            "p_max", "v_max", "t_max", "known", "mode", "busy")
    return dict(zip(keys, v))


def _wait_mreg_idle(timeout=1.5):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        regs = [_read_mregs(j) for j in range(3)]
        if not any(r["busy"] for r in regs):
            return regs
        time.sleep(0.02)
    raise RuntimeError("Motors did not answer the register request" + _why())


def _require_bus():
    if bus is None:
        raise RuntimeError("The arm driver board is not connected — check its USB cable and power "
                           "(it is found by itself)")


def _check_angles(t1, t2, t3):
    """Joint limits + parallelogram coupling. Returns (ok, reason)."""
    for name, v in (("theta1", t1), ("theta2", t2), ("theta3", t3)):
        lo, hi = JOINT_LIMITS[name]
        if v < lo or v > hi:
            return False, f"{name}={v:.2f} outside {lo} to {hi}"
    if t3 - t2 > J3_MINUS_J2_MAX:
        return False, f"theta3-theta2={t3 - t2:.2f} exceeds {J3_MINUS_J2_MAX} (arm can't fold that far)"
    return True, "OK"


def _trip(msg):
    """Something went wrong: switch every motor off (guide 6.3.6) and refuse moves until HOME."""
    global estop, _expect_enabled
    if not estop:
        log(msg)
    estop, _expect_enabled = True, False
    abort_motion.set()
    try:
        bus.write(R_ACTION, [2])
    except Exception:
        pass


def _poll_once():
    """Reads the board state into `motors` and checks watchdog and faults."""
    global _wd_trips, _reopen
    d = bus.read(R_STATE, STATE_LEN)
    for j, m in enumerate(motors):
        m.pos, m.vel, m.tau = struct.unpack_from("<fff", d, 0x0C + 12 * j)
        m.fb_age = struct.unpack_from("<H", d, 0x84 + 2 * j)[0]
        m.state = struct.unpack_from("<H", d, 0x8A + 2 * j)[0]
        m.err = d[0x92 + j]
        m.t_mos, m.t_rotor = d[0x95 + j], d[0x98 + j]
    trips = struct.unpack_from("<I", d, 0x80)[0]
    if _wd_trips is None:
        _wd_trips = trips
    elif trips != _wd_trips:
        _wd_trips = trips
        _trip("⛔ Board watchdog fired (PC was silent > 0.5 s): motors off and the board reset — "
              "it is connected again by itself, then press HOME")
        _reopen = True
    for j, m in enumerate(motors):
        if _expect_enabled and 8 <= m.err <= 14:
            _trip(f"⛔ J{j+1} motor fault: {ERR_TEXT[m.err]} — motors disabled. Press HOME to clear it")
        elif _expect_enabled and abs(m.tau) > MAX_TORQUE:
            _trip(f"⛔ J{j+1} torque {m.tau:+.1f} N·m above {MAX_TORQUE:g} — motors disabled")
        elif _expect_enabled and m.state & ST_FB_STALE:
            _trip(f"⛔ J{j+1} stopped answering (no feedback for 100 ms) — motors disabled. Check CAN wiring, then press HOME")
        elif _expect_enabled and not m.state & ST_ENABLED:
            _trip(f"⛔ J{j+1} switched itself off ({ERR_TEXT.get(m.err, m.err)}) — motors disabled. Press HOME")


def _poll_loop(b):
    global estop, _expect_enabled, _reopen
    fails = 0
    while bus is b:
        t = time.monotonic()
        try:
            _poll_once()
            fails = 0
            if _reopen:                       # write our settings into the reset board again
                _reopen = False
                bus_close()
        except Exception as e:
            fails += 1
            if fails == 5:                    # the board is gone (USB dropped, board reset or hung)
                estop, _expect_enabled = True, False
                abort_motion.set()
                log(f"⛔ Lost contact with the arm driver board ({e}). Its watchdog switches the motors "
                    "off by itself after 0.5 s — support the arm. Check the board's USB cable and power: "
                    "it is connected again by itself, then press HOME")
                bus_close()                   # moves now say "Not connected" instead of an I/O error
        time.sleep(max(0.0, POLL_PERIOD - (time.monotonic() - t)))


def _motor_positions_rad():
    """Fresh motor positions (motor frame, rad), also with the motors off."""
    with bus_lock:
        _refresh_feedback()
        _poll_once()
        return [m.pos for m in motors]


_last_cmd = None   # the last command block written (15 floats, motor frame)


def _write_cmd(p, v):
    """Position-mode targets (rad) and speed limits (rad/s, one value or one per joint) in one write."""
    global _last_cmd
    vals = []
    for j in range(3):
        vals += [float(p[j]), float(v[j] if isinstance(v, (list, tuple)) else v), 0.0, 0.0, 0.0]
    bus.write(R_CMD, struct.pack("<15f", *vals))
    _last_cmd = vals


def bus_open(dev):
    """Opens the board on port dev, checks it, reads the motors' registers and writes ours."""
    global bus, motors, _wd_trips, _expect_enabled
    if bus is not None:
        bus_close()
    b = _Board(dev)
    try:
        did = struct.unpack("<H", b.read(R_DEVICE_ID, 2))[0]
        if did != BOARD_DEVICE_ID:
            raise RuntimeError(f"{dev} is not the arm driver board (DEVICE_ID 0x{did:04X})")
        fw = b.read(R_STATE, 4)
        b.fw = (fw[3], fw[2], fw[1], fw[0])
        b.has_mreg = b.fw >= FW_MREG
        if not b.has_mreg:
            raise RuntimeError(f"Board firmware {'.'.join(map(str, b.fw))} cannot set the motors to Position "
                               f"mode — update it to {'.'.join(map(str, FW_MREG))} or newer")
        can_state, sys_state = b.read(0xD09E, 1)[0], b.read(0xD090, 2)[0]
        if not can_state & 0x80 or not sys_state & 0x08:
            raise RuntimeError(f"Board CAN not ready (CAN_STATE 0x{can_state:02X}, SYS_STATE 0x{sys_state:02X}) — "
                               "check the CAN module and power")
        b.write(R_CONFIG, struct.pack("<H", CONFIG_MSG))   # messages on, AUTO_SEND off
        b.write(R_MSG_CNT, [0])                       # start with an empty message queue
        bus, motors, _wd_trips, _expect_enabled = b, [_Joint() for _ in range(3)], None, False
        _poll_once()
        if any(m.err == 255 for m in motors):        # no feedback yet: a disable makes them answer
            b.write(R_ACTION, [2])
            t0 = time.monotonic()
            while time.monotonic() - t0 < 1.0 and any(m.err == 255 for m in motors):
                time.sleep(0.05)
                _poll_once()
        silent = [f"J{j+1}" for j, m in enumerate(motors) if m.err == 255]
        if silent:
            raise RuntimeError(f"{', '.join(silent)} do(es) not answer — check motor power and CAN wiring")
        if any(m.state & ST_ENABLED for m in motors):   # left on by an earlier session: start clean
            b.write(R_ACTION, [2])
            _wait_enabled(False, 0.5)
        log(f"Board on {dev}, firmware {'.'.join(map(str, b.fw))}")
        for j in range(3):
            b.write(R_MOTOR_CMD + j, [3])              # read every motor register (guide 6.4.3)
        regs = _wait_mreg_idle()
        for j, r in enumerate(regs):
            log(f"J{j+1} motor: mode {MOTOR_MODE_TEXT.get(r['mode'], r['mode'])}, P/V/T_MAX "
                f"{r['p_max']:g}/{r['v_max']:g}/{r['t_max']:g}, CAN timeout {r['can_timeout']}, "
                f"ACC/DEC {r['acc']:g}/{r['dec']:g}, position loop KP/KI {r['kp_apr']:g}/{r['ki_apr']:g}, "
                f"speed loop KP/KI {r['kp_asr']:g}/{r['ki_asr']:g}, MAX_SPD {r['max_spd']:g}")
        if not MOTORS.get("original_gains"):           # first connect ever: keep them for "Restore original"
            MOTORS["original_gains"] = [{k: r[k] for k in GAIN_KEYS} for r in regs]
            _save_settings()
            log("Original motor gains saved in settings.json")
        differ = [f"J{j+1}" for j, m in enumerate(motors) if m.state & ST_RANGE_DIFFERS]
        if differ:
            raise RuntimeError(f"{', '.join(differ)}: the motor's P/V/T_MAX differ from the board's — "
                               "positions would be scaled wrong, not enabling")
        if POS_ACC is not None:
            write_motor_ramps(POS_ACC, POS_DEC)
            log(f"Position-mode ramps set: ACC {POS_ACC:g}, DEC {POS_DEC:g}")
        for j, g in enumerate(MOTOR_GAINS):
            if g:
                write_motor_gains(j, g)
                log(f"J{j+1} motor gains set: {_gains_text(g)}")
        if MOTOR_CAN_TIMEOUT:
            for j in range(3):
                b.write(R_MREG + MREG_LEN * j + 0x1C, struct.pack("<I", MOTOR_CAN_TIMEOUT))
            _wait_mreg_idle()
    except Exception:
        bus_close()
        b.close()
        raise
    threading.Thread(target=_poll_loop, args=(b,), daemon=True).start()


def _set_position_mode():
    """
    Makes the board switch the motors to Position mode (guide 6.4); they power up in MIT.
    The motors take it only while disabled, so a holding arm goes limp for a moment and
    is then held again where it is (support it).
    """
    global _expect_enabled
    _poll_once()
    if list(bus.read(R_MODE, 3)) == [POSITION_MODE] * 3:
        return                                    # the board re-checks the motors before every enable
    was_enabled = any(m.state & ST_ENABLED for m in motors)
    _expect_enabled = False
    bus.write(R_ACTION, [2])
    _wait_enabled(False)
    t0 = time.monotonic()                         # guide 6.4.3: only when every ERR reads 0
    while any(m.err != 0 for m in motors) and time.monotonic() - t0 < 1.0:
        time.sleep(0.02)
        _poll_once()
    if any(m.err != 0 for m in motors):
        raise RuntimeError("Motors not confirmed disabled, mode not changed: " + ", ".join(
            f"J{j+1} {ERR_TEXT.get(m.err, m.err)}" for j, m in enumerate(motors)))
    bus.write(R_MODE, [POSITION_MODE] * 3)
    regs = _wait_mreg_idle()                      # the board writes CTRL_MODE and waits for the motor
    got = list(bus.read(R_MODE, 3))
    if got != [POSITION_MODE] * 3 or any(r["mode"] != POSITION_MODE for r in regs):
        raise RuntimeError(f"Motors did not take Position mode (board {got}, motors "
                           f"{[r['mode'] for r in regs]}){_why()}")
    log("Motors switched to Position mode")
    if was_enabled:
        enable_and_hold()


def enable_and_hold(clear_faults=False):
    """Enables all joints holding exactly where they are (guide 6.3): target = present position.
    Returns the joint positions (motor frame, rad)."""
    global _expect_enabled
    _check_stop()
    with bus_lock:                               # off: where the arm is NOW (it may have been moved by hand)
        if not _refresh_feedback() and not any(m.state & ST_ENABLED for m in motors):
            raise RuntimeError("The motors did not report where they are — not switched on "
                               "(check motor power and CAN wiring)")
    _poll_once()
    pos = [m.pos for m in motors]
    if not all(m.state & ST_ENABLED for m in motors):
        faulty = [j for j, m in enumerate(motors) if 8 <= m.err <= 14]
        if faulty and not clear_faults:
            raise RuntimeError("Motor fault: " + ", ".join(
                f"J{j+1} {ERR_TEXT[motors[j].err]} ({motors[j].t_mos}/{motors[j].t_rotor} °C)" for j in faulty)
                + " — press HOME to clear it")
        for j in faulty:
            log(f"Clearing J{j+1} fault: {ERR_TEXT[motors[j].err]}")
            bus.write(R_MOTOR_CMD + j, [2])           # clear the fault first (guide 6.6)
        t0 = time.monotonic()
        while faulty and time.monotonic() - t0 < 1.0:
            time.sleep(0.05)
            _poll_once()
            faulty = [j for j in faulty if motors[j].err != 0]
        if faulty:
            raise RuntimeError("Fault did not clear: " + ", ".join(
                f"J{j+1} {ERR_TEXT.get(motors[j].err, motors[j].err)}" for j in faulty))
        _write_cmd(pos, HOME_VEL)
        with bus_lock:                            # a STOP either comes before this or disables after it
            _check_stop()
            bus.write(R_ENABLE, [1, 1, 1])
        if not _wait_enabled(True, 1.5):          # includes the board's mode/range check (MODE_OK)
            bus.write(R_ACTION, [2])
            raise RuntimeError("Motors did not enable: " + ", ".join(
                f"J{j+1} {ERR_TEXT.get(m.err, m.err)}" for j, m in enumerate(motors)) + _why())
    _expect_enabled = True
    _check_stop()
    return pos


def send_pos_vel(t1, t2, t3, v1, v2, v3):
    """Joint targets (deg) with per-joint speed limits (rad/s). False if refused."""
    _require_bus()
    if estop:
        log("⚠️ Motors are off — press HOME first")
        return False
    ok, reason = _check_angles(t1, t2, t3)
    if not ok:
        log(f"⚠️ Refused: {reason}")
        return False
    _write_cmd([math.radians(d) * MOTOR_DIR[j] for j, d in enumerate((t1, t2, t3))],
               [v if v > 0 else FIXED_VEL for v in (v1, v2, v3)])
    return True


def _find_board():
    """The board's port (COM5, /dev/ttyACM0, /dev/cu.usbmodem…) found by its USB ID, else
    settings.json app.board_port if that port exists, else None."""
    ports = serial.tools.list_ports.comports()
    for p in ports:
        if p.vid == BOARD_VID and p.pid == BOARD_PID:
            return p.device
    if BOARD_PORT and any(p.device == BOARD_PORT for p in ports):
        return BOARD_PORT
    return None


def board_connect(dev):
    """Opens the board, switches the motors to Position mode and writes our settings. The
    motors stay off (HOME switches them on); current_pos is read from the encoders."""
    global estop
    with robot_motion_lock:
        abort_motion.clear()
        _reset_play_state()
        estop = True
        bus_open(dev)
        try:
            _set_position_mode()
        except Exception:
            bus_close()
            raise
        ang = [math.degrees(m.pos) * MOTOR_DIR[j] for j, m in enumerate(motors)]
        xyz = _tip_from_angles(ang)
        if xyz is not None:
            current_pos[:] = xyz
    log(f"✅ Arm driver board connected on {dev} (firmware {'.'.join(map(str, bus.fw))}) — "
        f"motors off at θ=({ang[0]:.2f}, {ang[1]:.2f}, {ang[2]:.2f}). Press HOME to switch them on")


def _board_watcher():
    """Connects the board whenever it is plugged in and not connected (checks every second)."""
    last_err = None
    while not _quitting:
        if bus is None:
            dev = _find_board()
            if dev is None:
                err = "Arm driver board not found — plug in its USB cable"
            else:
                try:
                    board_connect(dev)
                    err = None
                except Exception as e:
                    err = f"Board on {dev}: {e}"
            if err:
                board_status["text"] = err
                if err != last_err and dev is not None:
                    log(f"❌ {err} — trying again")
            last_err = err
        time.sleep(1.0 if bus is None else 0.5)


def bus_close():
    global bus, motors, _expect_enabled
    b = bus
    bus, motors, _expect_enabled = None, [], False   # stops the poll thread
    if b is not None:
        with bus_lock:
            b.close()


def _check_stop():
    global _expect_enabled
    if abort_motion.is_set():
        _expect_enabled = False
        raise RuntimeError("STOP was pressed — motors stay off. Press HOME to continue")


def _wait_enabled(want, timeout=1.2):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        _poll_once()
        if all(bool(m.state & ST_ENABLED) == want for m in motors):
            return True
        time.sleep(0.02)
    return False


def write_motor_ramps(acc, dec):
    """ACC/DEC into all three motors — only while they are disabled (guide 6.4.3)."""
    for j in range(3):
        base = R_MREG + MREG_LEN * j
        bus.write(base + 0x0, struct.pack("<f", acc))
        bus.write(base + 0x4, struct.pack("<f", -abs(dec)))
    regs = _wait_mreg_idle()
    bad = [f"J{j+1} ({r['acc']:g}/{r['dec']:g})" for j, r in enumerate(regs)
           if abs(r["acc"] - acc) > 1e-3 or abs(r["dec"] + abs(dec)) > 1e-3]
    if bad:
        raise RuntimeError("Motors did not take the ramps: " + ", ".join(bad) + _why())
    return regs


def _gains_text(g):
    return (f"position loop KP {g['kp_apr']:g} / KI {g['ki_apr']:g}, "
            f"speed loop KP {g['kp_asr']:g} / KI {g['ki_asr']:g}")


def write_motor_gains(j, g):
    """Joint j's own loop gains (dict with GAIN_KEYS) — only while disabled (guide 6.4.3)."""
    base = R_MREG + MREG_LEN * j
    for k in GAIN_KEYS:
        bus.write(base + GAIN_OFFSET[k], struct.pack("<f", float(g[k])))
    r = _wait_mreg_idle()[j]
    bad = [f"{k} {r[k]:g}" for k in GAIN_KEYS if abs(r[k] - g[k]) > 1e-4 * abs(g[k]) + 1e-9]
    if bad:
        raise RuntimeError(f"J{j+1} motor did not take the gains (reads {', '.join(bad)})" + _why())
    return r


def _step_metrics(seq, start, tgt):
    """One step of the step test: seq = [(t, deg)] from the moment the target changed."""
    d = tgt - start
    frac = [(t, (pos - start) / d) for t, pos in seq]
    t63 = next((t for t, f in frac if f >= 0.632), None)
    t95 = next((t for t, f in frac if f >= 0.95), None)
    settle = 0.0
    for k in range(len(frac) - 1, -1, -1):
        if abs(1 - frac[k][1]) > 0.05:
            settle = frac[k + 1][0] if k + 1 < len(frac) else None
            break
    tail = [pos for t, pos in seq if t >= seq[-1][0] - 0.2]
    side = [(pos - tgt) * (1 if d > 0 else -1) for t, pos in seq if t63 is not None and t >= t63]
    crossings = sum(1 for a, b in zip(side, side[1:]) if (a > 0) != (b > 0))
    return {"t63": t63, "t95": t95, "settle": settle,
            "overshoot": max(0.0, max(f for _, f in frac) - 1) * 100,
            "final_err": tgt - sum(tail) / len(tail), "crossings": crossings}


def _step_text(m):
    f = lambda v: "never" if v is None else f"{v:.2f} s"
    return (f"63% in {f(m['t63'])}, 95% in {f(m['t95'])}, settled (±5%) {f(m['settle'])}, "
            f"overshoot {m['overshoot']:.0f}%, {abs(m['final_err']):.3f}° short at the end"
            + (f", crossed the target {m['crossings']}×" if m["crossings"] > 1 else ""))


def gain_step_test(j, size):
    """
    Position mode: joint j steps `size` degrees and back (J2/J3: the way that lifts the pen),
    the others hold their targets; the encoder is recorded at the poll rate. Returns the
    metrics of both steps. Too much overshoot disables the motors.
    """
    _require_bus()
    if estop or not _expect_enabled or _last_cmd is None:
        raise RuntimeError("Motors are not holding — press HOME first")
    p = [_last_cmd[5 * k] for k in range(3)]
    v = [_last_cmd[5 * k + 1] for k in range(3)]
    q0 = [math.degrees(p[k]) * MOTOR_DIR[k] for k in range(3)]
    best = None
    for sgn in (1, -1):
        q = list(q0)
        q[j] += sgn * size
        if not _check_angles(*q)[0]:
            continue
        z = (fk_xyz(*q) or (0.0, 0.0, -1e9))[2]
        if best is None or (j > 0 and z > best[1]):
            best = (sgn, z)
    if best is None:
        raise RuntimeError(f"J{j+1} has no room for a {size:g}° step here — move the arm first")
    targets = (q0[j] + best[0] * size, q0[j])
    rows, res = [], []
    try:
        for phase, tgt in enumerate(targets):
            pk, vk = list(p), list(v)
            pk[j], vk[j] = math.radians(tgt) * MOTOR_DIR[j], GAIN_STEP_VEL
            start = math.degrees(motors[j].pos) * MOTOR_DIR[j]
            _check_stop()
            _write_cmd(pk, vk)
            t0 = time.monotonic()
            seq = []
            while time.monotonic() - t0 < GAIN_STEP_HOLD_S:
                if abort_motion.is_set():
                    raise RuntimeError("Step test stopped by STOP")
                m, now = motors[j], time.monotonic() - t0
                pos = math.degrees(m.pos) * MOTOR_DIR[j]
                seq.append((now, pos))
                rows.append((now + phase * GAIN_STEP_HOLD_S, phase, tgt, pos,
                             math.degrees(m.vel) * MOTOR_DIR[j], m.tau * MOTOR_DIR[j]))
                if abs(pos - tgt) > size + GAIN_STEP_RUNAWAY_DEG:
                    _trip(f"⛔ Step test: J{j+1} went {pos - tgt:+.2f}° past its target — motors disabled. "
                          "Lower the gain you raised last, then press HOME")
                    raise RuntimeError(f"J{j+1} overshot — gains too high")
                time.sleep(0.005)
            res.append(_step_metrics(seq, start, tgt))
    finally:
        if not estop and bus is not None:
            _write_cmd(p, v)      # whatever happened: back to the held targets
        try:
            with open(GAIN_STEP_FILE, "w") as f:
                f.write("t,phase,target_deg,pos_deg,vel_dps,torque\n")
                for r in rows:
                    f.write(",".join(f"{x:.5f}" for x in r) + "\n")
        except Exception:
            pass
    try:
        g = _read_mregs(j)
        new = not os.path.exists(GAIN_LOG_FILE)
        with open(GAIN_LOG_FILE, "a") as f:
            if new:
                f.write("time,joint,step_deg,kp_apr,ki_apr,kp_asr,ki_asr,acc,dec,"
                        "out_t63,out_t95,out_settle,out_overshoot,out_final_err,"
                        "back_t63,back_t95,back_settle,back_overshoot,back_final_err\n")
            f.write(",".join([time.strftime("%Y-%m-%d %H:%M:%S"), f"J{j+1}", f"{size:g}"]
                             + [f"{g[k]:g}" for k in ("kp_apr", "ki_apr", "kp_asr", "ki_asr", "acc", "dec")]
                             + [("" if m[k] is None else f"{m[k]:.4f}") for m in res
                                for k in ("t63", "t95", "settle", "overshoot", "final_err")]) + "\n")
    except Exception:
        pass
    return res


def _sync_current_pos():
    """After the arm was limp for a moment (mode or ramp change), where it really is now."""
    a = read_joint_angles()
    xyz = _tip_from_angles([a[1], a[2], a[3]]) if len(a) == 3 else None
    if xyz is not None:
        current_pos[:] = xyz


def _tip_from_angles(a):
    """Pen tip (world, cm) for joint angles a (deg), as current_pos keeps it: the z that
    z_comp turns back into these angles. None if the angles make no pose."""
    xyz = fk_xyz(*a)
    if xyz is not None:
        xyz[2] -= _paper_dz(xyz[0], xyz[1])
    return xyz


def _refresh_feedback():
    """A disabled motor only answers when the board sends it something (guide 6.2), so with the
    motors off M?_POS stays where it was at STOP, even after the arm was moved by hand. ACTION = 2
    (disable all — they are off already) makes all three answer (guide 6.3.1). Only when no joint
    is enabled. True when every motor has answered since."""
    _poll_once()
    if _expect_enabled or len(motors) != 3 or any(m.state & ST_ENABLED for m in motors):
        return False
    bus.write(R_ACTION, [2])
    t0 = time.monotonic()
    while time.monotonic() - t0 < 0.3:
        time.sleep(0.01)
        _poll_once()
        if all(m.fb_age / 1000.0 < time.monotonic() - t0 for m in motors):
            return True
    return False


def _arm_angles():
    """Joint angles (deg) where the arm really is with the motors off (fresh answers, see
    _refresh_feedback), or None if the motors did not answer."""
    with bus_lock:
        if not _refresh_feedback():
            return None
        return [math.degrees(m.pos) * MOTOR_DIR[j] for j, m in enumerate(motors)]


def disable_all():
    global _expect_enabled
    _expect_enabled = False
    bus.write(R_ACTION, [2])
    _wait_enabled(False, 0.5)
    if any(bus.read(R_ENABLE, 3)):               # guide 6.4: every M?_ENABLE must read 0
        bus.write(R_ENABLE, [0, 0, 0])
        if any(bus.read(R_ENABLE, 3)):
            raise RuntimeError("Motors did not disable — cut the motor power")


# ══════════════════════════════════════════════════════════════════════════════
#  MOTION — CNC-style planner, streaming and arrival
# ══════════════════════════════════════════════════════════════════════════════


def _joint_rate_per_cm(a, b, unit, length, ct1):
    """
    Largest joint speed (rad/s) needed per 1 cm/s of tip speed along the line
    a → b, sampled every ~1 cm. Used to cap a segment's speed so no motor
    has to exceed VEL_MAX.
    """
    h = 0.05
    n = max(1, min(20, int(math.ceil(length))))
    worst = 0.0
    for i in range(n + 1):
        f = i / n
        p = [a[k] + (b[k] - a[k]) * f for k in range(3)]
        q = [p[k] + unit[k] * h for k in range(3)]
        try:
            ip = calcIK(p[0], p[1], z_comp(*p), current_theta1=ct1)
            iq = calcIK(q[0], q[1], z_comp(*q), current_theta1=ip["theta1"])
        except ValueError:
            continue    # end of a reachable line can sit right on the edge
        for k in ("theta1", "theta2", "theta3"):
            worst = max(worst, abs(math.radians(iq[k] - ip[k])) / h)
    return worst


def _plan_path(start_xyz, points, speeds, ct1):
    """
    CNC-style look-ahead planner (same idea as Grbl).

    points: list of WORLD-SPACE tool-tip targets visited in order
    speeds: per-point requested speed in cm/s (None = TOOL_SPEED)

    Each straight segment gets a top speed (feed, TOOL_SPEED and the VEL_MAX
    joint limit). Each corner gets a max speed from JUNCTION_DEV, so gentle
    bends are taken at full speed and sharp corners slow right down. Backward
    + forward passes then make every entry/exit speed reachable with
    TOOL_ACCEL / TOOL_DECEL, starting and ending the whole path at rest.
    """
    v_top, A, D = TOOL_SPEED, TOOL_ACCEL, TOOL_DECEL
    a_corner = min(A, D)
    segs = []
    prev = list(start_xyz)
    for p, spd in zip(points, speeds):
        L = math.dist(prev, p)
        if L < 1e-6:
            continue
        u = [(p[k] - prev[k]) / L for k in range(3)]
        vmax = min(v_top, spd) if spd and spd > 0 else v_top
        rate = _joint_rate_per_cm(prev, p, u, L, ct1)
        if rate > 1e-9:
            vmax = min(vmax, 0.95 * VEL_MAX / rate)
        segs.append({"a": prev, "b": list(p), "L": L, "u": u, "vmax": vmax})
        prev = list(p)
    if not segs:
        return []

    # Junction speed limits (index j = speed at the START of segment j)
    n = len(segs)
    vj = [0.0] * (n + 1)              # path starts and ends at rest
    for j in range(1, n):
        s0, s1 = segs[j - 1], segs[j]
        cos_t = -sum(s0["u"][k] * s1["u"][k] for k in range(3))
        cos_t = max(-1.0, min(1.0, cos_t))
        sin_h = math.sqrt(0.5 * (1.0 - cos_t))
        if sin_h > 0.999999:          # straight through
            v = float("inf")
        else:
            v = math.sqrt(a_corner * JUNCTION_DEV * sin_h / (1.0 - sin_h))
        vj[j] = min(v, s0["vmax"], s1["vmax"])

    # Backward pass: must be able to slow down in time
    for i in range(n - 1, -1, -1):
        vj[i] = min(vj[i], math.sqrt(vj[i + 1] ** 2 + 2 * D * segs[i]["L"]))
    # Forward pass: must be able to speed up in time
    for i in range(n):
        vj[i + 1] = min(vj[i + 1], math.sqrt(vj[i] ** 2 + 2 * A * segs[i]["L"]))

    # Per-segment trapezoid: entry v0, exit v1, peak vp
    t0 = 0.0
    for i, s in enumerate(segs):
        v0, v1, L = vj[i], vj[i + 1], s["L"]
        x1 = (v1 ** 2 - v0 ** 2 + 2 * D * L) / (2 * (A + D))
        vp = min(s["vmax"], math.sqrt(max(0.0, v0 ** 2 + 2 * A * x1)))
        vp = max(vp, v0, v1, 1e-6)
        d_acc = (vp ** 2 - v0 ** 2) / (2 * A)
        d_dec = (vp ** 2 - v1 ** 2) / (2 * D)
        d_cr = max(0.0, L - d_acc - d_dec)
        s.update(v0=v0, v1=v1, vp=vp, d_acc=d_acc, d_cr=d_cr, A=A, D=D,
                 t_acc=(vp - v0) / A, t_cr=d_cr / vp, t_dec=(vp - v1) / D, t0=t0)
        s["T"] = s["t_acc"] + s["t_cr"] + s["t_dec"]
        t0 += s["T"]
    return segs


def _seg_s(s, t):
    """Distance along segment s at time t (0..s['T']) from its start."""
    if t <= s["t_acc"]:
        return s["v0"] * t + 0.5 * s["A"] * t * t
    t -= s["t_acc"]
    if t <= s["t_cr"]:
        return s["d_acc"] + s["vp"] * t
    t -= s["t_cr"]
    return min(s["L"], s["d_acc"] + s["d_cr"] + s["vp"] * t - 0.5 * s["D"] * t * t)


def _ramp_dirs(times, dirs):
    """Play directions averaged over a window: each switch becomes a short ramp. The window
    follows the lag (2 × LAG_COMP_S, at most PLAY_SWITCH_S): the lead then pushes at most
    half the play extra, and fast (tuned) motors are not slowed by a ramp made for slow ones."""
    if not any(dirs):
        return dirs
    half, lo, hi, acc = min(PLAY_SWITCH_S, 2 * LAG_COMP_S) / 2, 0, 0, 0.0
    out = []
    for t in times:
        while hi < len(times) and times[hi] <= t + half:
            acc += dirs[hi]; hi += 1
        while times[lo] < t - half:
            acc -= dirs[lo]; lo += 1
        out.append(acc / (hi - lo))
    return out


def stream_path(start_xyz, points, speeds, ct1, settle=False, stroke_start=False, close=False,
                after_close=False):
    """
    stroke_start: this path starts a pen-down stroke (remember where the pen touched).
    close: this path ends a closed stroke (it ends where the stroke started); its last
    CLOSE_BLEND_MM are bent onto the point where the pen touched, so the shape closes
    although the play correction has shifted the pen since then.
    after_close: the path right after a closed loop keeps that same small shift: a pen
    lift goes straight up instead of sliding back while it still touches, and a stroke
    that goes on (pupil outline → its fill) loses the shift over CLOSE_BLEND_MM.

    Streams a whole multi-point path as ONE continuous motion (no stop at
    each point). Waypoints go out at WP_RATE_HZ, plus one exactly on every
    corner so corners are not cut. IK for every waypoint is solved before
    the arm moves; any joint step that would still exceed VEL_MAX is
    stretched in time as a last safety net.
    """
    segs = _plan_path(start_xyz, points, speeds, ct1)
    if not segs:
        return
    T = segs[-1]["t0"] + segs[-1]["T"]
    dt = 1.0 / WP_RATE_HZ

    # Sample times: uniform grid + every segment end (corner), without
    # near-duplicates that would just flood the serial link.
    corners = [s["t0"] + s["T"] for s in segs]
    times, ci = [], 0
    for k in range(1, int(T / dt) + 1):
        t = k * dt
        while ci < len(corners) and corners[ci] <= t + 0.25 * dt:
            if not times or corners[ci] - times[-1] > 0.25 * dt:
                times.append(corners[ci])
            ci += 1
        if t - (times[-1] if times else 0.0) > 0.25 * dt:
            times.append(t)
    times += [c for c in corners[ci:] if not times or c - times[-1] > 1e-9]
    if not times or times[-1] < T - 1e-9:
        times.append(T)

    # Tip position at every sample
    tips = []
    si = 0
    for t in times:
        while si < len(segs) - 1 and t > segs[si]["t0"] + segs[si]["T"] + 1e-12:
            si += 1
        s = segs[si]
        d = _seg_s(s, t - s["t0"])
        tips.append(tuple(s["a"][k] + s["u"][k] * d for k in range(3)))
    xys = [(x, y) for x, y, _ in tips]
    r_before, t_before = _play_state["r"]["dir"], _play_state["t"]["dir"]   # sides taken up before
    dirs = raw_dirs = _radial_dirs(xys)
    sdirs = raw_sdirs = _side_dirs(xys)
    if LAG_COMP_S > 0:
        # The motors are slow (lag) to cross the play at a turning point, and the
        # pen draws a flat meanwhile. Ramp the switch (see _ramp_dirs) centred
        # on the turning point; the lead below then pushes it across in that time.
        dirs, sdirs = _ramp_dirs(times, dirs), _ramp_dirs(times, sdirs)
    comp = _side_offset(_radial_offset(xys, dirs), sdirs)

    # Where the pen is before this path moves (after taking up the play, see below)
    first_r = dirs[0] if dirs and dirs[0] else next((d for d in raw_dirs if d), 0)
    first_t = sdirs[0] if sdirs and sdirs[0] else next((d for d in raw_sdirs if d), 0)
    take_up = bool((RADIAL_BACKLASH_MM and first_r and abs(first_r - r_before) > 0.1) or
                   (SIDE_PLAY_MM and first_t and abs(first_t - t_before) > 0.1))
    if stroke_start:
        rr, tt = (first_r, first_t) if take_up else (r_before, t_before)
        _stroke_start["xy"] = _side_offset(_radial_offset([start_xyz[:2]], [rr]), [tt])[0]
    shift, _stroke_start["shift"] = _stroke_start.get("shift"), None
    if after_close and shift:
        if max(z for _, _, z in tips) - min(z for _, _, z in tips) > 0.005:
            comp = [(cx + shift[0], cy + shift[1]) for cx, cy in comp]   # pen lift: straight up
        else:
            # the stroke goes on (e.g. into the fill of a pupil): fade the shift out
            fade, acc = CLOSE_BLEND_MM / 10.0, 0.0
            for i in range(len(comp)):
                if i:
                    acc += math.dist(xys[i - 1], xys[i])
                f = max(0.0, 1.0 - acc / fade) if fade > 0 else 0.0
                if f <= 0:
                    break
                comp[i] = (comp[i][0] + f * shift[0], comp[i][1] + f * shift[1])
    if close and _stroke_start["xy"] is not None and CLOSE_BLEND_MM > 0 and len(comp) > 1:
        # Closed shape: the play correction shifted the pen since the stroke started, so the
        # end would land up to a play width beside the start (a gap in pupils and circles).
        # Bend the last part of the path onto the start; only that small shift, never more.
        dx, dy = _stroke_start["xy"][0] - comp[-1][0], _stroke_start["xy"][1] - comp[-1][1]
        if 1e-4 < math.hypot(dx, dy) <= (RADIAL_BACKLASH_MM + SIDE_PLAY_MM) / 10.0 + 0.01:
            run_len = sum(math.dist(xys[i], xys[i + 1]) for i in range(len(xys) - 1))
            blend = min(CLOSE_BLEND_MM / 10.0, run_len)
            acc, w = 0.0, [0.0] * len(comp)
            for i in range(len(xys) - 1, -1, -1):
                if i < len(xys) - 1:
                    acc += math.dist(xys[i], xys[i + 1])
                if acc >= blend or blend <= 0:
                    break
                w[i] = 1.0 - acc / blend
            comp = [(cx + wi * dx, cy + wi * dy) for (cx, cy), wi in zip(comp, w)]
            _stroke_start["shift"] = (dx, dy)

    # IK at every sample
    poses = []
    theta1_track = ct1
    for t, (x, y, z), (xc, yc) in zip(times, tips, comp):
        p = calcIK(xc, yc, z_comp(xc, yc, z), current_theta1=theta1_track)
        p["xyz"] = (x, y, z)            # world-space tip, for /progress
        theta1_track = p["theta1"]
        poses.append((t, p))

    joints = ("theta1", "theta2", "theta3")

    # Position mode: each motor's own loop follows like a first-order lag (measured
    # 0.7 s on this arm, 2026-10-26), which shrinks circles and leaves strokes
    # behind. Lead compensation: target + LAG_COMP_S × joint speed along the path,
    # so a motor with that lag lands on the path itself — including the ramped
    # play switch, which is how the motors get across the play quickly.
    # Per-joint lead (JOINT_LEAD_S): at fast drawing speeds J1 follows ~10 ms later than
    # J2/J3 (measured 2026-11-05), which pushes the pen sideways, opposite on the way back.
    # A few ms × joint speed, capped, so all joints arrive together; no fade needed.
    if (LAG_COMP_S > 0 or any(JOINT_LEAD_S)) and len(poses) > 2:
        qu, th1 = [], ct1
        for (x, y, z), (xc, yc) in zip(tips, comp):
            a = calcIK(xc, yc, z_comp(xc, yc, z), current_theta1=th1)
            th1 = a["theta1"]
            qu.append([a[k] for k in joints])
        cap = LAG_COMP_MAX_DEG
        for i in range(1, len(poses) - 1):       # the path starts and ends at rest: no lead there
            dtc = times[i + 1] - times[i - 1]
            if dtc <= 0:
                continue
            p = poses[i][1]
            # Lead only at drawing speeds: on a fast travel move a lead makes the
            # motors overshoot the end (and the pen lands off its start point);
            # plain lag there only arrives a little later, which the arrival wait covers.
            v = math.dist(tips[i + 1], tips[i - 1]) / dtc
            w = min(1.0, max(0.0, (LAG_COMP_FADE[1] - v) / (LAG_COMP_FADE[1] - LAG_COMP_FADE[0])))
            speed = [(qu[i + 1][kk] - qu[i - 1][kk]) / dtc for kk in range(3)]
            lead = [max(-cap, min(cap, w * LAG_COMP_S * speed[kk]))
                    + max(-JOINT_LEAD_MAX_DEG, min(JOINT_LEAD_MAX_DEG, JOINT_LEAD_S[kk] * speed[kk]))
                    for kk in range(3)]
            if not any(lead):
                continue
            led = [p[k] + lead[kk] for kk, k in enumerate(joints)]
            if _check_angles(*led)[0]:            # never lead a target past a joint limit
                for kk, k in enumerate(joints):
                    p[k] = led[kk]
    out = []
    t_prev = 0.0
    prev = calcIK(start_xyz[0], start_xyz[1], z_comp(*start_xyz), current_theta1=ct1)
    stretched = 0
    for t, p in poses:
        d_rad = [abs(math.radians(p[k] - prev[k])) for k in joints]
        step_dt = max(t - t_prev, 1e-4)
        if max(d_rad) / step_dt > VEL_MAX:
            step_dt = max(d_rad) / VEL_MAX
            stretched += 1
        vel = [min(VEL_MAX, max(VEL_MIN, d / step_dt * VEL_HEADROOM)) for d in d_rad]
        out.append((p, vel, step_dt))
        prev, t_prev = p, t

    length = sum(s["L"] for s in segs)
    t_real = sum(o[2] for o in out)
    log(f"Path: {len(segs)} segment(s), {length:.1f} cm in {t_real:.2f}s, "
        f"{len(out)} waypoints, peak {max(s['vp'] for s in segs):.1f} cm/s"
        + (f", {stretched} step(s) slowed by VEL_MAX" if stretched else ""))

    # Take up the play before drawing: the arm is at rest here; if this path starts
    # on the other side of the play, cross it first (the pen does not move while
    # the motors cross the gap) and wait, so the stroke doesn't start with a flat.
    if take_up:
        sx, sy = _side_offset(_radial_offset([start_xyz[:2]], [first_r]), [first_t])[0]
        q = calcIK(sx, sy, z_comp(sx, sy, start_xyz[2]), current_theta1=ct1)
        if send_pos_vel(q["theta1"], q["theta2"], q["theta3"], HOME_VEL, HOME_VEL, HOME_VEL):
            wait_until_arrived(q)

    late_count, late_max = 0, 0.0             # diagnostics, see below
    peak_tau = [0.0, 0.0, 0.0]
    t_next = time.monotonic()
    for p, vel, step_dt in out:
        if abort_motion.is_set():
            raise RuntimeError("Motion aborted by STOP")
        if not send_pos_vel(p["theta1"], p["theta2"], p["theta3"], *vel):
            raise RuntimeError("Move refused (motors off — press HOME — or a joint limit; see log)")
        motion_progress["xyz"] = p["xyz"]
        if motors:
            _track_rows.append([time.monotonic(), p["theta1"], p["theta2"], p["theta3"]] +
                               [math.degrees(m.pos) * MOTOR_DIR[j] for j, m in enumerate(motors)] +
                               [m.tau * MOTOR_DIR[j] for j, m in enumerate(motors)])
        for j, m in enumerate(motors):              # for choosing MAX_TORQUE from real drawing
            peak_tau[j] = max(peak_tau[j], abs(m.tau))
        t_next += step_dt
        wait = t_next - time.monotonic()
        if wait > 0:
            time.sleep(wait)
        elif wait < -0.005:                   # diagnostics: Python fell behind schedule
            late_count += 1
            late_max = max(late_max, -wait)

    # Diagnostics only (no effect on motion): "late" means Python had to send
    # waypoints in a burst to catch up with the schedule.
    if late_count:
        log(f"⚠️ DIAG: Python fell behind {late_count} time(s) (worst {late_max*1000:.0f} ms) "
            f"→ commands were sent in bursts")

    last = out[-1][0]
    log("Peak torque " + ", ".join(f"J{j+1} {t:.2f}" for j, t in enumerate(peak_tau))
        + f" N·m (trip at {MAX_TORQUE:g})")
    log(f"Commanded θ=({last['theta1']:.2f}, {last['theta2']:.2f}, {last['theta3']:.2f})")
    wait_until_arrived(last, settle=settle)


def read_joint_angles():
    """
    Real joint angles (deg, same convention as calcIK) as the board last
    reported them. Returns {1: θ1, 2: θ2, 3: θ3}, or {} if not available.
    """
    if bus is None:
        return {}
    try:
        pos = _motor_positions_rad()
    except Exception:
        return {}
    return {j + 1: math.degrees(p) * MOTOR_DIR[j] for j, p in enumerate(pos)}


def _track_wait(goal, a):
    """Encoder samples while waiting at a point, into the drawing record (sequences only)."""
    if motion_progress.get("running") and motors:
        _track_rows.append([time.monotonic(), *goal] + [a[j + 1] for j in range(3)] +
                           [m.tau * MOTOR_DIR[j] for j, m in enumerate(motors)])


def _settle(goal):
    """See SETTLE_TOL_DEG. Returns (max joint error, seconds waited)."""
    t0 = time.monotonic()
    hist, err = [], None
    while True:
        if abort_motion.is_set():
            raise RuntimeError("Motion aborted by STOP")
        a = read_joint_angles()
        now = time.monotonic()
        if len(a) == 3:
            _track_wait(goal, a)
            err = max(abs(a[j + 1] - goal[j]) for j in range(3))
            hist.append((now, [a[j + 1] for j in range(3)]))
            old = [h for h in hist if h[0] <= now - SETTLE_STILL_S]
            if err <= SETTLE_TOL_DEG or (old and max(abs(hist[-1][1][j] - old[-1][1][j])
                                                     for j in range(3)) < SETTLE_STILL_DEG):
                return err, now - t0
        if now - t0 >= SETTLE_MAX_S:
            return err, now - t0
        time.sleep(0.02)


def wait_until_arrived(target, timeout=None, settle=False):
    """
    Blocks until every joint is within ARRIVE_TOL_DEG of `target` (a calcIK pose dict),
    reading the encoders. settle: end of a pen-down stroke — then also wait for the last
    creep (see SETTLE_TOL_DEG). Returns False, with a warning, after the timeout.
    """
    goal = (target["theta1"], target["theta2"], target["theta3"])
    t_start = time.monotonic()
    limit = ARRIVE_TIMEOUT if timeout is None else timeout
    errs = None
    while time.monotonic() - t_start < limit:
        if abort_motion.is_set():
            raise RuntimeError("Motion aborted by STOP")
        time.sleep(0.02)                     # ~50 status reads per second is plenty
        a = read_joint_angles()
        if len(a) < 3:
            continue
        _track_wait(goal, a)
        errs = [a[j + 1] - goal[j] for j in range(3)]
        err = max(abs(e) for e in errs)
        if err <= ARRIVE_TOL_DEG:
            settled = ""
            if settle:
                e2, ts = _settle(goal)
                if e2 is not None:
                    settled = f", end of stroke: settled to {e2:.3f}° in {ts:.2f}s more"
            log(f"✓ Arrived (max joint error {err:.2f}°, waited {time.monotonic() - t_start:.2f}s{settled})")
            return True
    detail = "no encoder reading" if errs is None else (
        f"max joint error {max(abs(e) for e in errs):.2f}°; " + ", ".join(f"J{j+1} {errs[j]:+.2f}°" for j in range(3)))
    log(f"⚠️ Arm not within {ARRIVE_TOL_DEG}° after {limit:.1f}s ({detail}) — continuing")
    return False


def split_at_sharp_corners(start_xyz, points, speeds):
    """
    Splits a point list into runs that can be blended. A new run starts after
    any point where the direction turns by more than CORNER_STOP_DEG, so the
    arm stops exactly on that corner (and waits for the encoders) instead of
    cutting it. Returns a list of (points, speeds) runs.
    """
    runs = [([], [])]
    prev, prev_dir = list(start_xyz), None
    for p, s in zip(points, speeds):
        L = math.dist(prev, p)
        if L < 1e-6:
            continue
        d = [(p[k] - prev[k]) / L for k in range(3)]
        if prev_dir is not None and runs[-1][0]:
            cos_a = max(-1.0, min(1.0, sum(d[k] * prev_dir[k] for k in range(3))))
            if math.degrees(math.acos(cos_a)) > CORNER_STOP_DEG:
                runs.append(([], []))
        runs[-1][0].append(list(p))
        runs[-1][1].append(s)
        prev, prev_dir = list(p), d
    return [r for r in runs if r[0]]


# ── Slack compensation ────────────────────────────────────────────────────────
# There is slack between the motors and the pen: towards/away from the base
# (RADIAL_BACKLASH_MM, measured with radial_ruler_2way.gcode) and sideways
# (SIDE_PLAY_MM, base joint). Every target is shifted by half of it in the current
# direction of travel, so the slack is taken up as soon as the direction reverses.
# Play state per direction: "r" towards/away, "t" sideways. dir: +1 / −1 / 0 unknown;
# ext: furthest point reached in the current direction (cm).
_play_state = {"r": {"dir": 0, "ext": None}, "t": {"dir": 0, "ext": None}}


_stroke_start = {"xy": None, "shift": None}   # where the pen touched (corrected xy); shift kept for the lift


def _reset_play_state():
    for st in _play_state.values():
        st["dir"], st["ext"] = 0, None
    _stroke_start["xy"] = _stroke_start["shift"] = None


def _radial_offset(xys, dirs):
    """(x, y) shifted by dir × RADIAL_BACKLASH_MM/2 along the line from the base."""
    out = []
    for (x, y), dj in zip(xys, dirs):
        r = math.hypot(x, y)
        if r < 1e-6 or not dj:
            out.append((x, y))
            continue
        off = dj * RADIAL_BACKLASH_MM / 20.0     # mm → cm, half the play
        out.append((x + x / r * off, y + y / r * off))
    return out


def _radial_dirs(xys):
    """Towards/away direction (+1 out, −1 in) for every point of a planned path."""
    return _play_dirs([math.hypot(x, y) for x, y in xys], _play_state["r"], RADIAL_BACKLASH_MM)


def _side_dirs(xys):
    """Sideways direction (+1 = base angle increasing, −1 decreasing) for every point."""
    return _play_dirs([math.atan2(y, x) * SIDE_REF_CM for x, y in xys], _play_state["t"], SIDE_PLAY_MM)


def _side_offset(xys, dirs):
    """(x, y) shifted by dir × SIDE_PLAY_MM/2 sideways (perpendicular to the line from the base)."""
    out = []
    for (x, y), dj in zip(xys, dirs):
        r = math.hypot(x, y)
        if r < 1e-6 or not dj or not SIDE_PLAY_MM:
            out.append((x, y))
            continue
        off = dj * SIDE_PLAY_MM / 20.0           # mm → cm, half the play
        out.append((x - y / r * off, y + x / r * off))
    return out


def _play_dirs(rs, st, play):
    """
    Direction of travel (+1 / −1, 0 unknown) of a 1-D quantity along a planned
    path (distance from the base, or sideways position). A reversal is only
    confirmed once the path has gone RADIAL_REVERSE_MM back, but the whole path
    is known in advance, so the direction flips right after the turning point
    itself, not that much late. st carries the direction over between paths.
    """
    if not play or not rs:
        return [0] * len(rs)
    th = RADIAL_REVERSE_MM / 10.0
    d = st["dir"]
    dirs = []
    ext = rs[0] if st["ext"] is None else st["ext"]
    ext_i = lo_i = hi_i = 0       # index of the turning point candidates
    lo = hi = ext

    def flip(new_dir, k, i):
        # the turn happens where the path finally leaves the turning distance
        # (so a sideways stroke at that distance is finished first); samples
        # after it already belong to the new direction
        eps = RADIAL_FLIP_MM / 10.0
        near = [j for j in range(k, i) if abs(rs[j] - rs[k]) <= eps]
        k = near[-1] if near else i - 1          # i - 1 = -1: it turned before this path
        for j in range(k + 1, i + 1):
            dirs[j] = new_dir
        seg = range(k + 1, i + 1)
        j = (max if new_dir == 1 else min)(seg, key=lambda j: rs[j])
        return new_dir, rs[j], j

    for i, r in enumerate(rs):
        dirs.append(d)
        if d == 1:                               # moving out: track the furthest point
            if r > ext:
                ext, ext_i = r, i
            elif r < ext - th:                   # clearly turned back towards the base
                d, ext, ext_i = flip(-1, ext_i, i)
        elif d == -1:                            # moving in: track the nearest point
            if r < ext:
                ext, ext_i = r, i
            elif r > ext + th:                   # clearly turned back outwards
                d, ext, ext_i = flip(1, ext_i, i)
        else:                                    # direction not known yet
            if r < lo:
                lo, lo_i = r, i
            if r > hi:
                hi, hi_i = r, i
            if r > lo + th:
                d, ext, ext_i = flip(1, lo_i, i)
            elif r < hi - th:
                d, ext, ext_i = flip(-1, hi_i, i)
    st["dir"], st["ext"] = d, ext
    return dirs


# ══════════════════════════════════════════════════════════════════════════════
#  KINEMATICS AND WORKSPACE
#
#  The IK solves for the WRIST PIVOT (end of link 2); the pen tip is the pivot plus
#  the fixed, always-level tool offset (TOOL_DR outwards, TOOL_DZ up) in the arm's
#  vertical plane. theta1 = atan2(y, x).
#  Reachability is tested against the real (R, z) region traced through the joint
#  limits and the J3−J2 coupling (a Shapely polygon), not just single points.
# ══════════════════════════════════════════════════════════════════════════════
def calcIK(x, y, z, current_theta1=None):
    """
    Joint angles (deg) for the pen tip at world (x, y, z) cm. current_theta1: pick the
    base angle closest to it (no ±360° jumps). Raises ValueError outside the link-length
    workspace; joint limits are checked separately (_check_angles, is_reachable_xyz).
    """
    if abs(x) < 1e-5: x = 0.0
    if abs(y) < 1e-5: y = 0.0
    if abs(z) < 1e-5: z = 0.0
    theta1 = math.degrees(math.atan2(y, x))
    if current_theta1 is not None:
        theta1 = min([theta1, theta1 + 360, theta1 - 360], key=lambda a: abs(a - current_theta1))
    R = math.sqrt(x * x + y * y) - TOOL_DR           # reach of the wrist pivot
    if R < 0:
        raise ValueError("Target too close to base")
    z_prime = (z - TOOL_DZ) - H_BASE                  # wrist pivot height above the shoulder
    D = math.sqrt(R * R + z_prime * z_prime)
    if D > (L1 + L2) or D < abs(L1 - L2):
        raise ValueError("Target outside workspace")
    cos3 = max(-1.0, min(1.0, (L1**2 + L2**2 - D**2) / (2 * L1 * L2)))
    theta3 = math.degrees(math.acos(cos3))
    cosG = max(-1.0, min(1.0, (L1**2 + D**2 - L2**2) / (2 * L1 * D)))
    gamma = math.acos(cosG)
    j2 = math.degrees(math.atan2(z_prime, R)) + math.degrees(gamma)
    j2actual = 90.0 - j2
    j3actual = j2actual + (-theta3) + 90.0
    return {"theta1": round(theta1, 4), "theta2": round(j2actual, 4), "theta3": round(j3actual, 4), "R": round(R, 4)}


# ── Paper level ──────────────────────────────────────────────────────────────
# The paper (or the table under it) need not be level. PAPER_POINTS has 4 slots: points
# where the pen tip touched the paper, e.g. the 4 corners of the drawing area (any order),
# as the arm's own X, Y, Z (cm, world, uncorrected); None = not measured.
# Paper height: with 4 points the smooth surface z = a + b·x + c·y + d·x·y exactly through
# all of them (tilted both ways, plus a twist if the 4 are not on one plane); with 3 the flat
# plane through them; with 2 (or points in a row) a slope along the line through them.
# Outside the points: the height at the nearest edge, so it never runs away. The point
# nearest the arm is the reference: a commanded Z there is unchanged, and everywhere else
# the pen goes up or down with the paper, so one Z keeps the pen on the paper.
_paper = None
PAPER_ROW_CM = 3.0     # points all within this of one straight line count as a row


def _paper_pts():
    return [p for p in PAPER_POINTS if p]


def _build_paper():
    """Precomputes the paper surface from PAPER_POINTS for _paper_dz (call after every change)."""
    global _paper
    _paper = None
    pts = _paper_pts()
    if len(pts) < 2:
        return
    xy = np.array([p[:2] for p in pts], float)
    z = np.array([p[2] for p in pts], float)
    c = xy.mean(axis=0)
    u, v = np.linalg.svd(xy - c)[2]              # along the points, and across them
    if len(pts) >= 3 and np.abs((xy - c) @ v).max() > PAPER_ROW_CM:
        sc = float(np.abs(xy - c).max())         # scaled coordinates: a well-behaved fit
        q = (xy - c) / sc
        A = np.column_stack([np.ones(len(pts)), q[:, 0], q[:, 1]] + ([q[:, 0] * q[:, 1]] if len(pts) == 4 else []))
        if A.shape[1] == 4 and np.linalg.cond(A) > 1e4:
            A = A[:, :3]                         # 4 points placed so a twist can't be told: flat
        from scipy.spatial import ConvexHull
        pm = {"kind": "surface", "c": (float(c[0]), float(c[1]), sc),
              "coef": [float(k) for k in np.linalg.lstsq(A, z, rcond=None)[0]],
              "hull": [(float(xy[i][0]), float(xy[i][1])) for i in ConvexHull(xy).vertices]}   # anticlockwise
    else:
        sv = (xy - c) @ u
        order = np.argsort(sv)
        pm = {"kind": "line", "line": (float(c[0]), float(c[1]), float(u[0]), float(u[1])),
              "s": [float(sv[i]) for i in order], "z": [float(z[i]) for i in order]}
    near = min(pts, key=lambda p: math.hypot(p[0], p[1]))
    pm["ref"] = _paper_height(pm, near[0], near[1])
    _paper = pm


def _paper_height(pm, x, y):
    """Paper height (cm, the arm's own frame) at (x, y) for the surface pm."""
    if pm["kind"] == "line":
        cx, cy, ux, uy = pm["line"]
        return float(np.interp((x - cx) * ux + (y - cy) * uy, pm["s"], pm["z"]))
    hull, n = pm["hull"], len(pm["hull"])
    outside = any((hull[(k + 1) % n][0] - hull[k][0]) * (y - hull[k][1])
                  - (hull[(k + 1) % n][1] - hull[k][1]) * (x - hull[k][0]) < -1e-9 for k in range(n))
    if outside:                                  # the nearest point of the edge
        best = None
        for k in range(n):
            (ax, ay), (bx, by) = hull[k], hull[(k + 1) % n]
            ex, ey = bx - ax, by - ay
            t = max(0.0, min(1.0, ((x - ax) * ex + (y - ay) * ey) / (ex * ex + ey * ey or 1e-12)))
            px, py = ax + t * ex, ay + t * ey
            d2 = (px - x) ** 2 + (py - y) ** 2
            if best is None or d2 < best[0]:
                best = (d2, px, py)
        x, y = best[1], best[2]
    cx, cy, sc = pm["c"]
    qx, qy = (x - cx) / sc, (y - cy) / sc
    k = pm["coef"]
    return k[0] + k[1] * qx + k[2] * qy + (k[3] * qx * qy if len(k) == 4 else 0.0)


def _paper_dz(x, y):
    """How much higher (cm, negative = lower) the paper is at (x, y) than at the reference
    point, times PAPER_STRENGTH."""
    pm = _paper
    if pm is None or PAPER_STRENGTH == 0:
        return 0.0
    return PAPER_STRENGTH * (_paper_height(pm, x, y) - pm["ref"])


def _paper_info():
    """What the points say, for the dashboard: tilt (mm per 10 cm) and whether 4 points lie
    on one plane (the largest distance of a point from the plane through the other 3, mm)."""
    pts = _paper_pts()
    info = {"n": len(pts), "kind": _paper["kind"] if _paper else None}
    if _paper and _paper["kind"] == "surface":
        A = np.array([[1.0, p[0], p[1]] for p in pts])
        k = np.linalg.lstsq(A, np.array([p[2] for p in pts]), rcond=None)[0]
        info["tilt_x_mm"], info["tilt_y_mm"] = round(float(k[1]) * 100, 2), round(float(k[2]) * 100, 2)
        if len(pts) == 4:
            worst = None
            for i, p in enumerate(pts):
                o = [q for q in pts if q is not p]
                (x1, y1, z1), (x2, y2, z2), (x3, y3, z3) = o
                det = (x2 - x1) * (y3 - y1) - (x3 - x1) * (y2 - y1)
                if abs(det) < 1.0:
                    continue
                a = ((p[0] - x1) * (y3 - y1) - (x3 - x1) * (p[1] - y1)) / det
                b = ((x2 - x1) * (p[1] - y1) - (p[0] - x1) * (y2 - y1)) / det
                d = (p[2] - (z1 + a * (z2 - z1) + b * (z3 - z1))) * 10
                if worst is None or abs(d) > abs(worst):
                    worst = d
            if worst is not None:
                info["warp_mm"] = round(abs(worst), 2)
    return info


_build_paper()


def z_comp(x, y, z):
    """Z value to feed the IK so the real tip lands at the commanded z (paper level)."""
    return z + _paper_dz(x, y)


def _fk_rz(theta2_deg, theta3_deg):
    """Forward kinematics of the WRIST PIVOT in the (R, z) plane (theta1=0 reference)."""
    j2 = 90.0 - theta2_deg
    theta3raw = theta2_deg - theta3_deg + 90.0
    theta3raw_rad = math.radians(theta3raw)
    cosD = math.cos(theta3raw_rad)
    D2 = L1**2 + L2**2 - 2 * L1 * L2 * cosD
    if D2 < 0:
        return None
    D = math.sqrt(D2)
    if D < 1e-9:
        return None
    cosG = max(-1.0, min(1.0, (L1**2 + D**2 - L2**2) / (2 * L1 * D)))
    gamma = math.acos(cosG)
    base_angle_deg = j2 - math.degrees(gamma)
    base_angle = math.radians(base_angle_deg)
    R = D * math.cos(base_angle)
    z = D * math.sin(base_angle) + H_BASE
    return R, z


def fk_xyz(t1, t2, t3):
    """
    Forward kinematics of the TOOL TIP in world XYZ from joint angles
    (the inverse of calcIK, including the tool offset).
    """
    rz = _fk_rz(t2, t3)
    if rz is None:
        return None
    R, z = rz
    r_tip = R + TOOL_DR
    z_tip = z + TOOL_DZ
    t1r = math.radians(t1)
    return [r_tip * math.cos(t1r), r_tip * math.sin(t1r), z_tip]


def _joint_region_corners():
    """
    Corners (theta2, theta3) of the allowed joint region: the J2/J3 limit
    rectangle with the corner cut off by the parallelogram coupling
    theta3 <= theta2 + J3_MINUS_J2_MAX. Listed in order around the region.
    """
    t2_lo, t2_hi = JOINT_LIMITS["theta2"]
    t3_lo, t3_hi = JOINT_LIMITS["theta3"]
    c = J3_MINUS_J2_MAX
    corners = [(t2_lo, t3_lo), (t2_hi, t3_lo)]
    corners.append((t2_hi, min(t3_hi, t2_hi + c)))
    if t2_lo + c < t3_hi:                      # coupling cuts the top-left corner
        corners += [(t3_hi - c, t3_hi), (t2_lo, t2_lo + c)]
    else:
        corners.append((t2_lo, t3_hi))
    return corners


def _trace_rz_boundary(n=400):
    """Traces the reachable (R, z) region's boundary along the edges of the allowed joint region."""
    corners = _joint_region_corners()
    pts = []
    for (a2, a3), (b2, b3) in zip(corners, corners[1:] + corners[:1]):
        for f in np.linspace(0.0, 1.0, n, endpoint=False):
            p = _fk_rz(a2 + (b2 - a2) * f, a3 + (b3 - a3) * f)
            if p: pts.append(p)
    return np.array(pts)


_RZ_BOUNDARY = _trace_rz_boundary()
_RZ_POLY = _Polygon(_RZ_BOUNDARY).buffer(0)  # buffer(0) cleans up self-intersections from sampling noise
_eroded_cache = {}


def _eroded_polygon(margin):
    """Cached, properly eroded (inward-buffered) version of the reachable region polygon."""
    if margin not in _eroded_cache:
        _eroded_cache[margin] = _RZ_POLY if margin <= 0 else _RZ_POLY.buffer(-margin)
    return _eroded_cache[margin]


def is_reachable_xyz(x, y, z, margin=0):
    """
    The real reachability check used by move_cartesian and run_sequence.
    Checks (x, y, z) against the TRUE joint-limited workspace region
    (including concave parts of the boundary), not just a single
    pass/fail point. `margin` (same units as x/y/z) shrinks the accepted
    region inward, so moves are rejected before they reach the true
    mechanical edge instead of riding it.

    x, y, z is the TOOL TIP. It is converted to the wrist pivot (the point
    the polygon describes) by removing the fixed tool offset.

    IMPORTANT: this must always be called with WORLD-SPACE coordinates
    (i.e. user input + calibration offset already applied), since the
    joint-limit geometry it tests against is defined in the robot's
    physical frame, not whatever frame the user happens to be typing in.

    Returns (ok: bool, reason: str).
    """
    if abs(x) < 1e-9 and abs(y) < 1e-9:
        return False, "Target too close to base (x=y=0)"
    z = z_comp(x, y, z)          # the height the arm really goes to (paper level)

    theta1 = math.degrees(math.atan2(y, x))
    t1_lo, t1_hi = JOINT_LIMITS["theta1"]
    r_xy = math.hypot(x, y)
    theta1_margin_deg = math.degrees(margin / r_xy) if r_xy > 1e-6 else 0.0
    if theta1 < t1_lo + theta1_margin_deg or theta1 > t1_hi - theta1_margin_deg:
        return False, f"theta1={theta1:.2f} exceeds limit ({t1_lo} to {t1_hi}, margin={margin})"

    # tool tip -> wrist pivot (same conversion calcIK uses)
    R = r_xy - TOOL_DR
    z_wrist = z - TOOL_DZ
    region = _eroded_polygon(margin)
    if region.is_empty:
        return False, f"Margin {margin} too large — no valid region remains"
    if not region.contains(_Point(R, z_wrist)):
        return False, f"R={R:.2f}, z={z_wrist:.2f} (wrist) outside reachable region (margin={margin})"

    return True, "OK"


# The arm starts at the board's zero pose (all joints 0°) until the board is connected and its encoders are read.
current_pos[:] = _tip_from_angles([0.0, 0.0, 0.0])


# ── Inputs / outputs ─────────────────────────────────────────────────────────
# Same behaviour as the Arduino version's firmware (commands 2-10), now run here:
#   DO step: set the output.  End effector step: gripper / suction cup on its own pin only
#   (io.gripper_pin, PB10; closed / on = high, open / off = low), optional J4 angle.
#   IF  input = state → DO = do_state (else the opposite) / alarm likewise / move to a position.
#   WHILE input = state → DO = do_state / alarm on, until the input changes;
#   WHILE + move: move, then wait while input = state. STOP ends any wait.
IO_STEP_TYPES = ("do", "conditional", "gripper")
_IO_REGS = {"do": "reg_do", "di": "reg_di", "alarm": "reg_alarm", "j4": "reg_j4_angle"}


class IONotAvailable(RuntimeError):
    pass


def _io_addr(what):
    v = IO.get(_IO_REGS[what])
    if v in (None, ""):
        raise IONotAvailable(f"this board firmware has no {what.replace('_', ' ').upper()} register yet "
                             f"(settings.json io.{_IO_REGS[what]})")
    return int(v, 0) if isinstance(v, str) else int(v)


def _io_needs(step):
    """The registers a step needs."""
    t = step.get("type")
    if t == "do":
        return ["do"]
    if t == "gripper":
        return ["do"] + (["j4"] if _step_has_j4(step) else [])
    if t == "conditional":
        return ["di"] + {"do": ["do"], "alarm": ["alarm"]}.get(step.get("action"), [])
    return []


def _step_has_j4(step):
    return bool(step.get("j4", float(step.get("angle", 0) or 0) != 0))   # old steps: angle 0 = no J4


def _level(v):
    """'high'/'closed'/'on'/1 → 1, 'low'/'open'/'off'/0 → 0."""
    return 1 if str(v).strip().lower() in ("high", "closed", "on", "1", "true") else 0


def _check_channel(ch, count, kind):
    if not 1 <= ch <= count:
        raise ValueError(f"{kind} {ch} does not exist (this board has {count}, settings.json io.{kind.lower()}_pins)")


def _do_name(ch):
    return IO_DO_PINS[ch - 1] if 1 <= ch <= IO_DO_COUNT else f"DO {ch}"


def _di_name(ch):
    return IO_DI_PINS[ch - 1] if 1 <= ch <= IO_DI_COUNT else f"DI {ch}"


def io_set_do(ch, level):
    if ch == IO_GRIPPER_PIN:
        raise ValueError(f"{_do_name(ch)} is kept for the gripper — use the End Effector panel")
    _check_channel(ch, IO_DO_COUNT, "DO")
    _write_do_bit(ch, level)


def _write_do_bit(ch, level):
    addr = _io_addr("do")
    _require_bus()
    with bus_lock:                                # read-modify-write of the output bits
        bits = struct.unpack(IO_REG_FMT, bus.read(addr, IO_REG_N))[0]
        bits = bits | (1 << (ch - 1)) if level else bits & ~(1 << (ch - 1))
        bus.write(addr, struct.pack(IO_REG_FMT, bits))


def io_read_di(ch):
    _check_channel(ch, IO_DI_COUNT, "DI")
    addr = _io_addr("di")
    _require_bus()
    return (struct.unpack(IO_REG_FMT, bus.read(addr, IO_REG_N))[0] >> (ch - 1)) & 1


def io_set_alarm(level):
    addr = _io_addr("alarm")
    _require_bus()
    bus.write(addr, [1 if level else 0])


def io_set_end_effector(closed, j4_deg=None):
    """Gripper / suction cup, always on io.gripper_pin (PB10): closed / on = high, open / off = low."""
    _io_addr("do")
    a_j4 = _io_addr("j4") if j4_deg is not None else None
    _require_bus()
    with bus_lock:
        _write_do_bit(IO_GRIPPER_PIN, closed)
        if a_j4 is not None:
            bus.write(a_j4, struct.pack("<f", float(j4_deg)))


def _wait_while_di(ch, want):
    """Waits while input ch reads want; STOP ends the wait."""
    log(f"   waiting while {_di_name(ch)} is {'high' if want else 'low'}…")
    while io_read_di(ch) == want:
        if abort_motion.wait(IO_POLL_S):
            raise RuntimeError("Motion aborted by STOP")


def _move_to_user(x, y, z):
    """Straight-line move of the pen to a user-space point (conditional move)."""
    goal = [float(x) + x_offset, float(y) + y_offset, float(z) + z_offset]
    bad, reason = check_position_path([{"type": "position", "x": x, "y": y, "z": z}], current_pos)
    if bad is not None:
        raise ValueError(f"move to ({x}, {y}, {z}) unreachable ({reason})")
    try:
        ct1 = calcIK(*current_pos)["theta1"]
    except Exception:
        ct1 = None
    stream_path(tuple(current_pos), [goal], [None], ct1)
    current_pos[:] = goal


def run_io_step(step):
    """Runs one DO / conditional / end effector step (the robot motion lock is held)."""
    t = step.get("type")
    if t == "do":
        ch, lv = int(step["pin"]), _level(step["state"])
        io_set_do(ch, lv)
        log(f"   {_do_name(ch)} = {'high' if lv else 'low'}")
    elif t == "gripper":
        tool, closed, pin = int(step.get("gripper_type", 1)), _level(step.get("state", "open")), IO_GRIPPER_PIN
        j4 = float(step.get("angle", 0) or 0) if _step_has_j4(step) else None
        io_set_end_effector(closed, j4)
        name = "Gripper" if tool == 1 else "Suction cup"
        st = ("closed" if closed else "open") if tool == 1 else ("on" if closed else "off")
        log(f"   {name} {st} ({_do_name(pin)} {'high' if closed else 'low'})" + (f", J4 {j4:.2f}°" if j4 is not None else ""))
    elif t == "conditional":
        mode, action = str(step.get("mode", "IF")).upper(), step.get("action", "do")
        ch, want = int(step["di_pin"]), _level(step["di_state"])
        hit = io_read_di(ch) == want
        cond = f"{mode} {_di_name(ch)} = {'high' if want else 'low'}"
        if action in ("do", "alarm"):
            lv = _level(step["do_state"] if action == "do" else step["alarm_state"])
            out = (lambda v: io_set_do(int(step["do_pin"]), v)) if action == "do" else io_set_alarm
            what = _do_name(int(step['do_pin'])) if action == "do" else "alarm"
            if mode == "WHILE":
                if hit:
                    out(lv)
                    log(f"   {cond}: {what} = {'high' if lv else 'low'}")
                    _wait_while_di(ch, want)
                else:
                    log(f"   {cond}: no (input is not {'high' if want else 'low'})")
            else:
                out(lv if hit else 1 - lv)
                log(f"   {cond}: {'yes' if hit else 'no'} → {what} = {'high' if (lv if hit else 1 - lv) else 'low'}")
        elif action == "move":
            x, y, z = step["x"], step["y"], step["z"]
            if mode == "WHILE":
                _move_to_user(x, y, z)
                log(f"   {cond}: moved to ({float(x):.2f}, {float(y):.2f}, {float(z):.2f})")
                _wait_while_di(ch, want)
            elif hit:
                _move_to_user(x, y, z)
                log(f"   {cond}: yes → moved to ({float(x):.2f}, {float(y):.2f}, {float(z):.2f})")
            else:
                log(f"   {cond}: no → no move")
        else:
            raise ValueError(f"unknown conditional action '{action}'")
    else:
        raise ValueError(f"'{t}' is not an I/O step")


def check_position_path(steps, start_world):
    """
    Checks every straight line between consecutive "position" steps (starting
    from start_world) against the reachable workspace, sampling every
    PATH_CHECK_STEP cm — not just the end points, since a line between two
    reachable points can still cut through an unreachable corner.

    steps are USER-SPACE; start_world is WORLD-SPACE.
    Returns (None, None) if the whole path is fine, else (step_index, reason).
    """
    prev = list(start_world)
    for i, step in enumerate(steps):
        if step.get("type") != "position":
            continue
        goal = [float(step["x"]) + x_offset,
                float(step["y"]) + y_offset,
                float(step["z"]) + z_offset]
        ok, reason = is_reachable_xyz(*goal)          # the target itself first: the clearest message
        if not ok:
            return i, f"target ({goal[0]:.1f},{goal[1]:.1f},{goal[2]:.1f}) is out of reach: {reason}"
        n = max(1, int(math.ceil(math.dist(prev, goal) / PATH_CHECK_STEP)))
        for j in range(1, n + 1):
            q = [prev[k] + (goal[k] - prev[k]) * j / n for k in range(3)]
            ok, reason = is_reachable_xyz(*q)
            if not ok:
                where = "target" if j == n else f"on the way, at ({q[0]:.1f},{q[1]:.1f},{q[2]:.1f})"
                return i, f"{where}: {reason}"
        prev = goal
    return None, None


def _joint_approach(start_world, goal_world):
    """
    Joint-space travel move (like the MG400's MovJ) for reaching the first point
    of a sequence when the straight line would leave the workspace. Every joint
    goes linearly from its start to its end angle, all arriving together, so the
    whole move stays inside the joint limits and the J3−J2 coupling (all linear).
    Returns the goal angles, or raises if the pen would dip on the way.
    """
    a = calcIK(start_world[0], start_world[1], z_comp(*start_world))
    b = calcIK(goal_world[0], goal_world[1], z_comp(*goal_world), current_theta1=a["theta1"])
    qa = [a["theta1"], a["theta2"], a["theta3"]]
    qb = [b["theta1"], b["theta2"], b["theta3"]]
    ok, why = _check_angles(*qb)
    if not ok:
        raise ValueError(f"first point out of the joint limits: {why}")
    low = min(start_world[2], goal_world[2]) - APPROACH_DIP_TOL
    for i in range(1, 101):
        q = [qa[k] + (qb[k] - qa[k]) * i / 100 for k in range(3)]
        tip = _tip_from_angles(q)
        if tip is not None and tip[2] < low:
            raise ValueError(f"joint-space approach would bring the pen down to z={tip[2]:.1f} "
                             f"on the way — move the arm closer to the drawing first")
    return qb


def check_sequence(steps):
    """
    Path check for a whole sequence from where the arm is now. If only the way to
    the first point leaves the workspace, plans a joint-space approach instead.
    Returns (bad_step_index, reason, approach) — approach is (goal, angles) or None.
    """
    steps = [{"type": "position", "x": st["x"], "y": st["y"], "z": st["z"]}
             if st.get("type") == "conditional" and st.get("action") == "move" else st for st in steps]
    bad, reason = check_position_path(steps, current_pos)
    first = next((k for k, st in enumerate(steps) if st.get("type") == "position"), None)
    if bad is None or bad != first or "on the way" not in reason:
        return bad, reason, None
    fp = steps[first]
    goal = [float(fp["x"]) + x_offset, float(fp["y"]) + y_offset, float(fp["z"]) + z_offset]
    try:
        approach = (goal, _joint_approach(current_pos, goal))
    except ValueError as e:
        return bad, f"{reason}; a joint-space approach doesn't work either: {e}", None
    bad, reason = check_position_path(steps, goal)
    return bad, reason, approach if bad is None else None


def joint_approach_move(qb):
    """Synchronised joint move to qb (deg): every joint arrives at the same time."""
    now = read_joint_angles()
    qa = [now[1], now[2], now[3]] if len(now) == 3 else qb
    d = [abs(qb[k] - qa[k]) for k in range(3)]
    big = max(d) or 1.0
    if not send_pos_vel(*qb, *[max(0.05, FIXED_VEL * dk / big) for dk in d]):   # rad/s each, same duration
        raise RuntimeError("Approach move refused (motors off — press HOME — or a joint limit; see log)")
    wait_until_arrived({"theta1": qb[0], "theta2": qb[1], "theta3": qb[2]}, timeout=15.0)


# ══════════════════════════════════════════════════════════════════════════════
#  FLASK ROUTES
# ══════════════════════════════════════════════════════════════════════════════
@app.route("/")
def dashboard_page():
    return send_from_directory(HERE, "dashboard.html")


@app.route("/feedback")
def feedback_page():
    return send_from_directory(HERE, "feedback.html")


@app.route("/icon.png")
def icon():
    return send_from_directory(HERE, "icon.png")


@app.route("/status", methods=["GET", "POST"])
def status():
    """For the dashboard's status line (board, motors) and its position boxes: where the
    robot is (the last commanded pen tip), in the dashboard's frame and as joint angles."""
    b = bus
    on = b is not None and _expect_enabled and not estop
    x, y, z = current_pos
    try:
        q = calcIK(x, y, z_comp(x, y, z))
        joints = [round(q[k], 2) for k in ("theta1", "theta2", "theta3")]
    except Exception:
        joints = None
    a = None
    if b is not None and not on and robot_motion_lock.acquire(blocking=False):
        try:
            a = _arm_angles()
        except Exception:
            a = None
        finally:
            robot_motion_lock.release()
    tip = _tip_from_angles(a) if a else None
    if tip is not None:              # motors off: the arm may be moved by hand — where it really is
        x, y, z = tip
        joints = [round(v, 2) for v in a]
    return jsonify(connected=b is not None, board=f"Board on {b.port}" if b else board_status["text"],
                   motors_on=on, arm_live=a is not None, joint_speed=FIXED_VEL,
                   xyz=[round(x - x_offset, 2), round(y - y_offset, 2), round(z - z_offset, 2)],
                   joints=joints, log=pop_logs())


@app.route("/quit", methods=["POST"])
def quit_app():
    """Switches the motors off, closes the board and ends the server (the app)."""
    global _quitting
    _quitting = True
    if bus is not None:
        try:
            disable_all()
        except Exception as e:
            log(f"⚠️ Switch-off before quitting failed: {e}")
        bus_close()
    log("Server stopped — motors off")
    threading.Timer(0.3, os._exit, (0,)).start()
    return jsonify(ok=True, log=pop_logs())


def _password_ok(pw):
    return hmac.compare_digest(hashlib.sha256(pw.encode()).hexdigest(), APP["settings_password_sha256"])


def _locked():
    return not hmac.compare_digest(str((request.json or {}).get("key", "")), UNLOCK_KEY)


LOCKED_REPLY = ["🔒 Motor settings are locked — open them with the password"]


def protected(route):
    """Routes that change the motor settings need the key from /unlock."""
    @functools.wraps(route)
    def check(*a, **k):
        if _locked():
            return jsonify(ok=False, log=LOCKED_REPLY), 403
        return route(*a, **k)
    return check


@app.route("/unlock", methods=["POST"])
def unlock():
    """Motor settings page: the password (settings.json app.settings_password_sha256) → the key."""
    if _password_ok(str((request.json or {}).get("password", ""))):
        return jsonify(ok=True, key=UNLOCK_KEY)
    time.sleep(1.0)                                # slows down guessing
    return jsonify(ok=False, log=["🔒 Wrong password"])


@app.route("/drawing_settings", methods=["POST"])
def drawing_settings():
    """Slack compensation (mm) and lag compensation (s) from the dashboard, saved in
    settings.json. Without values it just returns the current ones."""
    global RADIAL_BACKLASH_MM, LAG_COMP_S, SIDE_PLAY_MM, JOINT_LEAD_S
    data = request.json or {}
    try:
        if "play_mm" in data or "lag_s" in data or "side_mm" in data or "joint_lead_s" in data:
            if _locked():
                return jsonify(ok=False, log=LOCKED_REPLY), 403
            play = float(data.get("play_mm", RADIAL_BACKLASH_MM))
            side = float(data.get("side_mm", SIDE_PLAY_MM))
            lag = float(data.get("lag_s", LAG_COMP_S))
            jl = [float(v) for v in data.get("joint_lead_s", JOINT_LEAD_S)]
            if not (-5.0 <= play <= 5.0 and -5.0 <= side <= 5.0 and 0.0 <= lag <= 1.5):
                raise ValueError("play compensation must be −5…5 mm and lag compensation 0…1.5 s")
            if len(jl) != 3 or not all(-0.05 <= v <= 0.05 for v in jl):
                raise ValueError("joint lead must be 3 values of −0.05…0.05 s")
            RADIAL_BACKLASH_MM, SIDE_PLAY_MM, LAG_COMP_S, JOINT_LEAD_S = play, side, lag, jl
            _reset_play_state()
            _save_settings()
            log(f"✅ Drawing corrections: play {play:g} mm, sideways play {side:g} mm, lag {lag:g} s, "
                f"joint lead {', '.join(f'{v * 1000:g}' for v in jl)} ms")
        return jsonify(ok=True, play_mm=RADIAL_BACKLASH_MM, side_mm=SIDE_PLAY_MM, lag_s=LAG_COMP_S,
                       joint_lead_s=JOINT_LEAD_S, log=pop_logs())
    except Exception as e:
        log(f"❌ {e}")
        return jsonify(ok=False, log=pop_logs())


@app.route("/motor_ramps_read", methods=["POST"])
def motor_ramps_read():
    """The motors' current ACC/DEC (as the board last read them)."""
    try:
        _require_bus()
        if not bus.has_mreg:
            return jsonify(ok=False, log=[])
        r = _read_mregs(0)
        return jsonify(ok=True, acc=r["acc"], dec=abs(r["dec"]), log=pop_logs())
    except Exception as e:
        return jsonify(ok=False, error=str(e), log=pop_logs())


@app.route("/motor_ramps", methods=["POST"])
@protected
def motor_ramps():
    """
    Sets the Position-mode ramps (ACC, DEC) in all three motors. The motors take
    them only while disabled, so a holding arm goes limp for a moment and is then
    held again where it is (support it).
    """
    global POS_ACC, POS_DEC
    data = request.json or {}
    if not robot_motion_lock.acquire(blocking=False):
        return jsonify(ok=False, log=["⚠️ Robot is busy."]), 423
    try:
        _require_bus()
        if not bus.has_mreg:
            raise RuntimeError(f"Board firmware {'.'.join(map(str, bus.fw))} cannot set motor registers — "
                               f"update it to {'.'.join(map(str, FW_MREG))} or newer")
        acc, dec = float(data["acc"]), abs(float(data["dec"]))
        if not (0 < acc <= RAMP_MAX and 0 < dec <= RAMP_MAX):
            raise ValueError(f"ACC and DEC must be above 0 and at most {RAMP_MAX:g}")
        was_enabled = _expect_enabled and not estop
        if was_enabled:
            disable_all()
        write_motor_ramps(acc, dec)
        POS_ACC, POS_DEC = acc, dec
        _save_settings()
        log(f"✅ Position-mode ramps: ACC {acc:g}, DEC {dec:g} (all motors)")
        if was_enabled and not estop:             # a STOP pressed meanwhile keeps the motors off
            enable_and_hold()
            _sync_current_pos()
        return jsonify(ok=True, acc=acc, dec=dec, log=pop_logs())
    except Exception as e:
        log(f"❌ {e}")
        return jsonify(ok=False, log=pop_logs())
    finally:
        robot_motion_lock.release()


@app.route("/motor_gains_read", methods=["POST"])
def motor_gains_read():
    """The motors' own loop gains (as the board last read them) and the original ones."""
    try:
        _require_bus()
        if not bus.has_mreg:
            return jsonify(ok=False, log=[])
        regs = [_read_mregs(j) for j in range(3)]
        return jsonify(ok=True, gains=[{k: r[k] for k in GAIN_KEYS} for r in regs],
                       original=MOTORS["original_gains"], log=pop_logs())
    except Exception as e:
        return jsonify(ok=False, error=str(e), log=pop_logs())


@app.route("/motor_gains", methods=["POST"])
@protected
def motor_gains():
    """
    Sets one joint's own loop gains (Position mode). The motor takes them only while
    disabled, so a holding arm goes limp for a moment and is then held again (support it).
    {"joint": 1-3, "kp_apr":…, "ki_apr":…, "kp_asr":…, "ki_asr":…} or {"joint": n, "restore": true}.
    """
    data = request.json or {}
    if not robot_motion_lock.acquire(blocking=False):
        return jsonify(ok=False, log=["⚠️ Robot is busy."]), 423
    try:
        _require_bus()
        if not bus.has_mreg:
            raise RuntimeError(f"Board firmware {'.'.join(map(str, bus.fw))} cannot set motor registers — "
                               f"update it to {'.'.join(map(str, FW_MREG))} or newer")
        j = int(data["joint"]) - 1
        if j not in (0, 1, 2):
            raise ValueError("joint must be 1, 2 or 3")
        cur = _read_mregs(j)
        if data.get("restore"):
            orig = MOTORS["original_gains"]
            if not orig:
                raise RuntimeError("No original gains in settings.json yet (they are read when the board first connects)")
            g = {k: float(orig[j][k]) for k in GAIN_KEYS}
        else:
            g = {k: float(data[k]) for k in GAIN_KEYS}
            orig = MOTORS["original_gains"]
            for k in GAIN_KEYS:
                if not (math.isfinite(g[k]) and g[k] >= 0):
                    raise ValueError(f"{k} must be 0 or more")
                if g[k] > cur[k] * (1 + 1e-6):
                    if cur[k] > 0:
                        cap = cur[k] * GAIN_MAX_STEP
                    elif k == "ki_apr":
                        cap = GAIN_FIRST_KI_APR * g["kp_apr"]
                    else:
                        cap = float(orig[j][k]) if orig else 0.0
                    if g[k] > cap * (1 + 1e-6):
                        raise ValueError(f"J{j+1} {k} {cur[k]:g} → {g[k]:g} is too big a step at once "
                                         f"(at most {cap:g} now) — raise it in steps, with a step test after each")
        was_enabled = _expect_enabled and not estop
        if was_enabled:
            disable_all()
        write_motor_gains(j, g)
        MOTOR_GAINS[j] = g
        _save_settings()
        log(f"✅ J{j+1} motor gains{' restored' if data.get('restore') else ''}: {_gains_text(g)}"
)
        if was_enabled and not estop:             # a STOP pressed meanwhile keeps the motors off
            enable_and_hold()
            _sync_current_pos()
        return jsonify(ok=True, gains=g, log=pop_logs())
    except Exception as e:
        log(f"❌ {e}")
        return jsonify(ok=False, log=pop_logs())
    finally:
        robot_motion_lock.release()


@app.route("/gain_step", methods=["POST"])
@protected
def gain_step():
    """Step test of one joint (Position mode): {"joint": 1-3, "size": degrees}."""
    data = request.json or {}
    if not robot_motion_lock.acquire(blocking=False):
        return jsonify(ok=False, log=["⚠️ Robot is busy."]), 423
    try:
        j = int(data["joint"]) - 1
        size = float(data.get("size", 1.0))
        if j not in (0, 1, 2) or not (0.1 <= size <= GAIN_STEP_MAX_DEG):
            raise ValueError(f"joint 1-3 and a step of 0.1-{GAIN_STEP_MAX_DEG:g}°")
        res = gain_step_test(j, size)
        summary = [f"J{j+1} step {size:g}° out: {_step_text(res[0])}", f"J{j+1} back: {_step_text(res[1])}"]
        for line in summary:
            log("📈 " + line)
        return jsonify(ok=True, results=res, summary=summary, log=pop_logs())
    except Exception as e:
        log(f"❌ {e}")
        return jsonify(ok=False, log=pop_logs())
    finally:
        robot_motion_lock.release()


@app.route("/zero", methods=["POST"])
@protected
def zero():
    """Motor settings, Zero position. Without "save": the joint angles as the motors read them now.
    {"save": true, "joints": [1, 2, 3]}: with the motors off and the arm held in the 0° pose (base
    straight ahead, upper arm straight up, forearm level), each motor saves where it is as its 0°
    (guide: M?_CMD = 1, only while the joint is disabled; kept in the motor over a power cycle)."""
    data = request.json or {}
    try:
        _require_bus()
        if data.get("save"):
            joints = sorted({int(j) for j in data.get("joints", [1, 2, 3])})
            if not joints or any(j not in (1, 2, 3) for j in joints):
                raise ValueError("joints must be 1-3")
            if not robot_motion_lock.acquire(blocking=False):
                return jsonify(ok=False, log=["⚠️ Robot is busy."]), 423
            try:
                with bus_lock:
                    _poll_once()
                    on = [j + 1 for j, m in enumerate(motors) if m.state & ST_ENABLED]
                if not estop or _expect_enabled or on:
                    raise RuntimeError("The motors are on: press STOP first (support the arm), "
                                       "then hold it in the 0° pose and save again")
                before = read_joint_angles()
                for j in joints:
                    bus.write(R_MOTOR_CMD + j - 1, [1])
                time.sleep(0.3)                          # the motors answer with their new position
                after = read_joint_angles()
                for j in joints:
                    log(f"✅ J{j} zero saved: it read {before.get(j, float('nan')):+.2f}°, "
                        f"now {after.get(j, float('nan')):+.2f}°")
                    if not abs(after.get(j, 99.0)) < 0.5:
                        log(f"⚠️ J{j} does not read 0° after saving — check the log for a refusal and save again")
                _sync_current_pos()
            finally:
                robot_motion_lock.release()
        a = read_joint_angles()
        return jsonify(ok=True, angles=[round(a[j], 2) if j in a else None for j in (1, 2, 3)],
                       motors_on=_expect_enabled, log=pop_logs())
    except Exception as e:
        log(f"❌ {e}")
        return jsonify(ok=False, log=pop_logs())


@app.route("/calibrate", methods=["POST"])
def calibrate():
    """
    Sets the offset so that USER-SPACE (0,0,0) maps to wherever the arm
    physically is right now (current_pos, which is world-space).
    world = user + offset  =>  offset = world_now - user_now
    Since "user (0,0,0)" is the calibration reference, offset = current_pos.
    (current_pos itself is unaffected — it stays in world-space — only
    the user<->world mapping changes.)
    """
    global x_offset, y_offset, z_offset
    x_offset, y_offset, z_offset = current_pos
    log(f"✅ Calibrated. Offsets: X={x_offset:.2f}, Y={y_offset:.2f}, Z={z_offset:.2f}")
    return jsonify(ok=True, log=pop_logs())


@app.route("/move_cartesian", methods=["POST"])
def move_cartesian():
    """Straight-line move of the pen tip to (x, y, z) in USER space (jogging, Move to
    Position). If the straight line would leave the workspace: a joint-space move."""
    if not robot_motion_lock.acquire(blocking=True, timeout=35):
        return jsonify(ok=False, log=["⚠️ Robot is busy."]), 423
    try:
        data = request.json
        abort_motion.clear()
        goal = [float(data["x"]) + x_offset, float(data["y"]) + y_offset, float(data["z"]) + z_offset]
        ok, reason = is_reachable_xyz(*goal, margin=JOG_MARGIN)
        if not ok:
            return jsonify(ok=False, log=pop_logs() + [reason])
        start = list(current_pos)                  # already world-space
        try:
            ct1 = calcIK(*start)["theta1"]
        except Exception:
            ct1 = None
        n = max(1, int(math.ceil(math.dist(start, goal) / PATH_CHECK_STEP)))
        straight_ok = all(is_reachable_xyz(*[start[k] + (goal[k] - start[k]) * j / n
                                             for k in range(3)])[0] for j in range(1, n + 1))
        if straight_ok:
            stream_path(start, [goal], [None], ct1)
        else:                                      # e.g. a long jog / Go to origin past the fold limit
            log("Joint move: a straight line from here would leave the workspace")
            try:
                qb = _joint_approach(start, goal)
            except ValueError as e:
                return jsonify(ok=False, log=pop_logs() + [f"⚠️ Not moving: {e}"])
            joint_approach_move(qb)
        current_pos[:] = goal
        return jsonify(ok=True, log=pop_logs())
    except Exception as e:
        log(f"❌ {e}")
        return jsonify(ok=False, log=pop_logs())
    finally:
        robot_motion_lock.release()


@app.route("/run_sequence", methods=["POST"])
def run_sequence():
    """Runs a step list (position / delay / DO / conditional / end effector) — the Sequence tab
    and G-code. The whole path is
    checked first; consecutive positions are drawn as one blended path."""
    steps = request.json.get("steps", [])
    if not robot_motion_lock.acquire(blocking=False):
        return jsonify(ok=False, log=["⚠️ Robot is busy."]), 423

    try:
        abort_motion.clear()
        _track_rows.clear()
        motion_progress["xyz"] = tuple(current_pos)
        motion_progress["running"] = True
        log(f"▶ Sequence start — {len(steps)} step(s)")

        other = next((k for k, st in enumerate(steps)
                      if st.get("type") not in ("position", "delay") + IO_STEP_TYPES), None)
        if other is not None:
            raise ValueError(f"Step {other + 1} is a '{steps[other].get('type')}' step, which this app "
                             "can't run — nothing was moved")
        for k, st in enumerate(steps):              # I/O the board can't do: refuse before moving
            for what in _io_needs(st):
                try:
                    _io_addr(what)
                except IONotAvailable as e:
                    raise ValueError(f"Step {k + 1} ({st.get('type')}): {e} — nothing was moved")
        cond_moves = any(st.get("type") == "conditional" and st.get("action") == "move" for st in steps)
        # Check the whole path before moving anything, so a long sequence
        # (e.g. G-code) can't stop half-way at an unreachable point.
        bad, reason, approach = check_sequence(steps)
        if bad is not None:
            raise ValueError(f"Step {bad+1} unreachable ({reason}) — nothing was moved")
        if approach:
            goal, qb = approach
            log(f"   Approach: joint move to ({goal[0]:.1f}, {goal[1]:.1f}, {goal[2]:.1f}) — "
                "a straight line from here would leave the workspace")
            joint_approach_move(qb)
            current_pos[:] = goal

        i = 0
        while i < len(steps):
            if abort_motion.is_set():
                raise RuntimeError("Motion aborted by STOP")
            step = steps[i]
            if step.get("type") == "position":
                # Consecutive position steps run as ONE blended path (like a
                # CNC controller): the arm only slows where the corner angle
                # or a delay step in between requires it.
                j = i
                while j < len(steps) and steps[j].get("type") == "position":
                    j += 1
                block = steps[i:j]
                if cond_moves:                       # a conditional move may have put the arm elsewhere
                    bad, reason = check_position_path(block, current_pos)
                    if bad is not None:
                        raise ValueError(f"Step {i + bad + 1} unreachable from where the arm is now ({reason})")
                pts = [[float(s["x"]) + x_offset,
                        float(s["y"]) + y_offset,
                        float(s["z"]) + z_offset] for s in block]   # WORLD-SPACE
                speeds = [s.get("speed") for s in block]
                log(f"── Steps {i+1}-{j}/{len(steps)}: path through {len(block)} point(s)")

                # Sharp corners → separate runs, each ending in a full stop
                # and an encoder arrival check (stream_path waits at its end).
                runs = split_at_sharp_corners(tuple(current_pos), pts, speeds)
                if len(runs) > 1:
                    log(f"   {len(runs)} run(s): exact stop at {len(runs) - 1} "
                        f"corner(s) sharper than {CORNER_STOP_DEG:g}°")
                # Strokes: runs that stay at one height, right after the pen went down
                flat, z_in = [], []
                z0 = current_pos[2]
                for run_pts, _ in runs:
                    z_in.append(z0)
                    flat.append(all(abs(p[2] - z0) < 0.005 for p in run_pts))
                    z0 = run_pts[-1][2]
                stroke_xyz, closed_prev = None, False
                for k, (run_pts, run_speeds) in enumerate(runs):
                    start_xyz = tuple(current_pos)   # already world-space
                    # the next run lifts the pen: this one ends a stroke (see SETTLE_TOL_DEG)
                    lift_next = k + 1 < len(runs) and runs[k + 1][0][0][2] > run_pts[-1][2] + 0.05
                    went_down = k > 0 and not flat[k - 1] and runs[k - 1][0][-1][2] < z_in[k - 1] - 0.05
                    starts = flat[k] and went_down
                    if starts:
                        stroke_xyz, away = start_xyz, 0.0
                    elif not flat[k]:
                        stroke_xyz = None
                    # a closed loop: the stroke comes back to where the pen touched (at its end,
                    # or part-way when the pen goes on, e.g. a pupil outline and then its fill)
                    if stroke_xyz is not None:
                        away = max([away] + [math.dist(p[:2], stroke_xyz[:2]) for p in run_pts])
                    closes = bool(flat[k] and stroke_xyz is not None and away > 0.05 and
                                  math.dist(run_pts[-1], stroke_xyz) < 0.01)
                    try:
                        ct1 = calcIK(*start_xyz)["theta1"]
                    except Exception:
                        ct1 = None
                    stream_path(start_xyz, run_pts, run_speeds, ct1, settle=lift_next,
                                stroke_start=starts, close=closes, after_close=closed_prev and not flat[k])
                    closed_prev = closes
                    if closes:
                        stroke_xyz = None                 # one loop per stroke
                    current_pos[:] = run_pts[-1]
                i = j
                continue

            if step.get("type") in IO_STEP_TYPES:
                log(f"── Step {i+1}/{len(steps)}: {step.get('type')}")
                run_io_step(step)
                i += 1
                continue

            ms = float(step.get("ms", 1000))         # delay
            log(f"── Step {i+1}/{len(steps)}: delay {ms:.0f} ms")
            if abort_motion.wait(ms / 1000.0):
                raise RuntimeError("Motion aborted by STOP")
            i += 1

        log("🎉 Sequence complete")
        return jsonify(ok=True, log=pop_logs())

    except ValueError as e:
        log(f"⚠️ {e}")
        return jsonify(ok=False, log=pop_logs())
    except Exception as e:
        log(f"❌ Sequence error: {e}")
        return jsonify(ok=False, log=pop_logs())
    finally:
        motion_progress["running"] = False
        if _track_rows:
            try:
                with open(TRACK_FILE, "w") as f:
                    f.write("t,t1_cmd,t2_cmd,t3_cmd,t1_act,t2_act,t3_act,tau1,tau2,tau3\n")
                    t0 = _track_rows[0][0]
                    for r in _track_rows:
                        f.write(",".join([f"{r[0] - t0:.4f}"] + [f"{v:.4f}" for v in r[1:]]) + "\n")
                os.makedirs(TRACK_DIR, exist_ok=True)     # every run kept: plot_drawing.py <gcode> tracks/...
                shutil.copy(TRACK_FILE, os.path.join(TRACK_DIR, time.strftime("track_%Y%m%d_%H%M%S.csv")))
            except Exception:
                pass   # recording must never break motion
        robot_motion_lock.release()


@app.route("/check_path", methods=["POST"])
def check_path():
    """Dry-run reachability check of a step list from the current position."""
    steps = request.json.get("steps", [])
    try:
        bad, reason, _ = check_sequence(steps)
    except (KeyError, ValueError, TypeError) as e:
        return jsonify(ok=False, step=None, reason=f"Bad step data: {e}")
    if bad is None:
        return jsonify(ok=True, step=None, reason="")
    return jsonify(ok=False, step=bad, reason=reason)


@app.route("/boxing", methods=["GET", "POST"])
def boxing_settings():
    """Boxing (G-code page): how high above the G-code origin and how fast the pen goes
    round the drawing's rectangle. The dashboard builds and runs the moves itself."""
    b = SETTINGS.get("boxing", {})
    return jsonify(height_cm=float(b.get("height_cm", 2.0)), speed_cm_s=float(b.get("speed_cm_s", 3.0)))


@app.route("/image_to_gcode", methods=["GET", "POST"])
def image_to_gcode_route():
    """A picture (form field "image") → G-code text, stencil style (image_to_gcode.py).
    GET returns the default options from settings.json."""
    try:
        import image_to_gcode
    except ImportError as e:
        return jsonify(ok=False, error=f"The picture converter is not installed ({e}): run the installer again")
    if request.method == "GET":
        return jsonify(ok=True, defaults=image_to_gcode.load_defaults())
    f = request.files.get("image")
    if f is None:
        return jsonify(ok=False, error="No picture received")
    opts = {}
    for k in ("size_mm", "fill_mm", "photo_dark_percent", "feed_mm_min", "fill_feed_mm_min"):
        try:
            if request.form.get(k, "").strip():
                opts[k] = float(request.form[k])
        except ValueError:
            return jsonify(ok=False, error=f"{k} is not a number")
    if "stencil" in request.form:
        opts["stencil"] = request.form["stencil"] in ("1", "true", "on")
    try:
        text, info = image_to_gcode.convert(f.read(), os.path.basename(f.filename or "picture"), **opts)
    except ValueError as e:
        return jsonify(ok=False, error=str(e))
    info.pop("strokes_mm")
    log(f"🖼 {f.filename} → G-code: {info['width_mm']:g} x {info['height_mm']:g} mm, {info['strokes']} strokes")
    return jsonify(ok=True, gcode=text, info=info, log=pop_logs())


@app.route("/progress", methods=["GET", "POST"])
def progress():
    """Commanded tool-tip position (USER-SPACE, cm) while a sequence runs."""
    xyz = motion_progress["xyz"]
    user = None if xyz is None else [xyz[0] - x_offset, xyz[1] - y_offset, xyz[2] - z_offset]
    return jsonify(running=motion_progress["running"], xyz=user)


@app.route("/move_angles", methods=["POST"])
def move_angles():
    """Forward-kinematics tab: joint-space move at the dashboard Speed, then wait."""
    if not robot_motion_lock.acquire(blocking=True, timeout=35):
        return jsonify(ok=False, log=["⚠️ Robot is busy."]), 423
    try:
        data = request.json
        t1, t2, t3 = float(data["theta1"]), float(data["theta2"]), float(data["theta3"])
        v = min(max(float(data.get("speed") or FIXED_VEL), 0.05), VEL_MAX)     # rad/s
        log(f"Moving joints θ=({t1:.2f}, {t2:.2f}, {t3:.2f}) at {v:g} rad/s")
        abort_motion.clear()
        if not send_pos_vel(t1, t2, t3, v, v, v):
            return jsonify(ok=False, log=pop_logs())
        wait_until_arrived({"theta1": t1, "theta2": t2, "theta3": t3}, timeout=15.0)
        xyz = _tip_from_angles([t1, t2, t3])
        if xyz is not None:
            current_pos[:] = xyz
        return jsonify(ok=True, log=pop_logs())
    except Exception as e:
        log(f"❌ {e}")
        return jsonify(ok=False, log=pop_logs())
    finally:
        robot_motion_lock.release()


@app.route("/io_info", methods=["GET"])
def io_info():
    """For the Sequence tab: how many DO/DI channels, and which I/O the board firmware has."""
    have = {}
    for what in _IO_REGS:
        try:
            _io_addr(what)
            have[what] = True
        except IONotAvailable:
            have[what] = False
    return jsonify(ok=True, do_count=IO_DO_COUNT, di_count=IO_DI_COUNT, do_pins=IO_DO_PINS, di_pins=IO_DI_PINS,
                   gripper_pin=IO_GRIPPER_PIN, gripper_name=_do_name(IO_GRIPPER_PIN), have=have,
                   approach_cm=APPROACH_CM, auto_delay_ms=AUTO_DELAY_MS)


def _io_reply(fn):
    """Runs an I/O action now (Apply buttons) under the robot motion lock."""
    if not robot_motion_lock.acquire(blocking=False):
        return jsonify(ok=False, log=["⚠️ Robot is busy."]), 423
    try:
        abort_motion.clear()
        fn()
        return jsonify(ok=True, log=pop_logs())
    except (IONotAvailable, ValueError) as e:
        log(f"⚠️ {e}")
        return jsonify(ok=False, error=str(e), log=pop_logs())
    except Exception as e:
        log(f"❌ {e}")
        return jsonify(ok=False, error=str(e), log=pop_logs())
    finally:
        robot_motion_lock.release()


@app.route("/set_do", methods=["POST"])
def set_do():
    """{"pin": n, "state": "high"/"low"} — sets a digital output now."""
    d = request.get_json(silent=True) or {}
    return _io_reply(lambda: run_io_step({"type": "do", "pin": d.get("pin"), "state": d.get("state")}))


@app.route("/conditional_action", methods=["POST"])
def conditional_action():
    """A conditional step (IF/WHILE on an input), run now. A move needs the motors on."""
    d = dict(request.get_json(silent=True) or {}, type="conditional")
    return _io_reply(lambda: run_io_step(d))


@app.route("/gripper", methods=["POST"])
def gripper():
    """{"type": 1 gripper / 2 suction, "state": "open"/"closed", "j4": bool, "angle": deg} — now (on PB10)."""
    d = request.get_json(silent=True) or {}
    return _io_reply(lambda: run_io_step({"type": "gripper", "gripper_type": d.get("type", 1),
                                          "state": d.get("state", "open"), "j4": d.get("j4", False),
                                          "angle": d.get("angle", 0)}))


@app.route('/stop', methods=['POST'])
def stop():
    """Emergency stop: abort streaming and switch the motors off (they go limp).
    Moves are refused until HOME."""
    global estop
    abort_motion.set()   # makes a running stream_path / run_sequence bail out
    estop = True
    try:
        _require_bus()
        disable_all()
        log("⛔ STOPPED — motors disabled. Press HOME to continue.")
        return jsonify(ok=True, log=pop_logs())
    except Exception as e:
        log(f"❌ STOP: {e}")
        return jsonify(ok=False, error=str(e), log=pop_logs())


def _paper_list():
    """The 4 point slots for the dashboard (user frame): None, or X, Y, Z and how much
    higher than the reference point (mm)."""
    pts = _paper_pts()
    near = min(pts, key=lambda p: math.hypot(p[0], p[1])) if pts else None
    return [None if p is None else
            {"x": round(p[0] - x_offset, 2), "y": round(p[1] - y_offset, 2), "z": round(p[2] - z_offset, 2),
             "dz_mm": round((p[2] - near[2]) * 10, 1), "ref": p is near} for p in PAPER_POINTS]


def _paper_reply(ok=True, **kw):
    return jsonify(ok=ok, points=_paper_list(), strength=PAPER_STRENGTH, info=_paper_info(), **kw)


@app.route('/paper_level', methods=['GET', 'POST'])
def paper_level():
    """Paper level points (see _paper_dz). POST {"action": "set", "slot": 0..3} stores where the
    pen is now as that point (it must touch the paper; HOLD HERE first), {"action": "delete",
    "slot": i}, {"action": "clear"}, {"action": "strength", "value": 0..1.5}."""
    global PAPER_STRENGTH
    if request.method == 'GET':
        return _paper_reply()
    data = request.get_json(silent=True) or {}
    action = data.get("action")
    if not robot_motion_lock.acquire(blocking=False):
        return jsonify(ok=False, error="The robot is busy", log=["⚠️ Robot is busy."]), 423
    try:
        motors_on = bus is not None and _expect_enabled and not estop
        if action in ("set", "delete"):
            slot = int(data.get("slot", -1))
            if not 0 <= slot < 4:
                raise ValueError("No such point")
        if action == "set":
            _require_bus()
            if motors_on:
                a = [math.degrees(p) * MOTOR_DIR[j] for j, p in enumerate(_motor_positions_rad())]
            else:
                a = _arm_angles()
                if a is None:
                    raise RuntimeError("The motors did not report where the arm is — try again")
            xyz = fk_xyz(*a)                     # the arm's own height, without the paper level
            if xyz is None:
                raise RuntimeError("Could not work out where the pen is")
            others = [(k, p) for k, p in enumerate(PAPER_POINTS) if p and k != slot]
            if others:
                mean_z = sum(p[2] for _, p in others) / len(others)
                if abs(xyz[2] - mean_z) > PAPER_MAX_DIFF_CM:
                    raise RuntimeError(f"This point is {abs(xyz[2] - mean_z) * 10:.0f} mm "
                                       f"{'higher' if xyz[2] > mean_z else 'lower'} than the others — "
                                       f"is the pen touching the paper? (not saved)")
            for k, p in others:
                if math.hypot(p[0] - xyz[0], p[1] - xyz[1]) < PAPER_SAME_SPOT_CM:
                    raise RuntimeError(f"This is the same place as point {k + 1} — spread the 4 points "
                                       f"out, e.g. the corners of the drawing (not saved)")
            PAPER_POINTS[slot] = [float(v) for v in xyz]
            msg = (f"📏 Paper level: point {slot + 1} at X {xyz[0] - x_offset:.2f}, Y {xyz[1] - y_offset:.2f}, "
                   f"Z {xyz[2] - z_offset:.2f} cm")
        elif action == "delete":
            PAPER_POINTS[slot] = None
            msg = f"📏 Paper level: point {slot + 1} deleted"
        elif action == "clear":
            PAPER_POINTS[:] = [None] * 4
            msg = "📏 Paper level cleared — the paper counts as flat"
        elif action == "strength":
            v = float(data.get("value"))
            if not 0.0 <= v <= 1.5:
                raise ValueError("Strength must be 0–150 %")
            PAPER_STRENGTH = round(v, 3)
            msg = f"📏 Paper level strength {PAPER_STRENGTH * 100:.0f} %"
        else:
            raise ValueError("Unknown action")
        _build_paper()
        _save_settings()
        if motors_on:                            # the arm holds still; its Z in the new frame
            a = [math.degrees(p) * MOTOR_DIR[j] for j, p in enumerate(_motor_positions_rad())]
            tip = _tip_from_angles(a)
            if tip is not None:
                current_pos[:] = tip
        n = len(_paper_pts())
        if action != "strength" and n < 4:
            msg += f" ({n} of 4 points)"
        log(msg)
        info = _paper_info()
        if "warp_mm" in info:
            log(f"📏 Paper tilt: {info['tilt_x_mm']:+.1f} mm per 10 cm along X, {info['tilt_y_mm']:+.1f} along Y; "
                f"the 4 points are {info['warp_mm']:.1f} mm off one flat plane")
        return _paper_reply(log=pop_logs())
    except Exception as e:
        log(f"❌ Paper level: {e}")
        return _paper_reply(False, error=str(e), log=pop_logs())
    finally:
        robot_motion_lock.release()


@app.route('/hold_here', methods=['POST'])
def hold_here():
    """Switches the motors on holding exactly where the arm is — no move — e.g. after it was
    placed by hand with the motors off. Clears a previous STOP, like HOME without the move."""
    global estop
    if not robot_motion_lock.acquire(blocking=False):
        return jsonify(ok=False, log=["⚠️ Robot is busy."]), 423
    try:
        _require_bus()
        abort_motion.clear()
        _reset_play_state()
        _set_position_mode()                     # the board may have reset (watchdog)
        pos = enable_and_hold(clear_faults=True)
        estop = False
        tip = _tip_from_angles([math.degrees(p) * MOTOR_DIR[j] for j, p in enumerate(pos)])
        if tip is not None:
            current_pos[:] = tip
        x, y, z = current_pos[0] - x_offset, current_pos[1] - y_offset, current_pos[2] - z_offset
        log(f"✅ Motors on, holding here: X {x:.2f}, Y {y:.2f}, Z {z:.2f} cm")
        return jsonify(ok=True, xyz=[round(x, 2), round(y, 2), round(z, 2)], log=pop_logs())
    except Exception as e:
        log(f"❌ {e}")
        return jsonify(ok=False, error=str(e), log=pop_logs())
    finally:
        robot_motion_lock.release()


@app.route('/home', methods=['POST'])
def home():
    """
    Enables the motors (holding where they are, no jump), then moves every
    joint to 0° at HOME_VEL and waits until it has arrived. current_pos is
    then the home pose. Clears a previous STOP.
    """
    global estop
    if not robot_motion_lock.acquire(blocking=True, timeout=35):
        return jsonify(ok=False, log=["⚠️ Robot is busy."]), 423
    try:
        _require_bus()
        abort_motion.clear()
        _reset_play_state()
        _set_position_mode()                     # the board may have reset (watchdog)
        enable_and_hold(clear_faults=True)
        estop = False
        if not send_pos_vel(0.0, 0.0, 0.0, HOME_VEL, HOME_VEL, HOME_VEL):
            raise RuntimeError("Home move refused — see the log")
        arrived = wait_until_arrived({"theta1": 0.0, "theta2": 0.0, "theta3": 0.0}, timeout=15.0)
        home_xyz = _tip_from_angles([0.0, 0.0, 0.0])
        if home_xyz is not None:
            current_pos[:] = home_xyz
        log("✅ Homed" if arrived else "⚠️ Home: not fully arrived within 15 s")
        return jsonify(ok=True, log=pop_logs())
    except Exception as e:
        log(f"❌ {e}")
        return jsonify(ok=False, error=str(e), log=pop_logs())
    finally:
        robot_motion_lock.release()


STATE_BITS = ("ENABLE_REQ", "ENABLED", "FAULT", "FB_STALE", "FB_SEEN", "WD_OVERRIDE", "ENABLING",
              "DISABLING", "MODE_OK", "MREG_BUSY", "RANGE_DIFFERS")
SYS_BITS = ("WD_ARMED", "WD_TRIPPED", "HOST_SEEN", "CAN_READY", "USB_ACTIVE", "RS485_ACTIVE")
CAN_STATE_TEXT = {0: "no MCP2515", 1: "error-active (normal)", 2: "warning", 3: "error-passive", 4: "bus-off"}
WD_ACTION_TEXT = {0: "DAMP", 1: "DISABLE", 2: "HOLD", 3: "RESET"}


def _bits(v, names):
    return ", ".join(n for k, n in enumerate(names) if v >> k & 1) or "—"


def board_report():
    """Everything the board reports (guide 5.2-5.3, one read of 0xD000-0xD1B7), as tables for
    feedback.html: [{"title", "cols", "rows": [[name, unit, value, …]]}]. A value starting
    with ⚠ is shown in red."""
    d = bus.read(R_STATE, BANK_LEN)
    f32 = lambda o: struct.unpack_from("<f", d, o)[0]
    u32 = lambda o: struct.unpack_from("<I", d, o)[0]
    u16 = lambda o: struct.unpack_from("<H", d, o)[0]
    J = range(3)
    num = lambda v, p=3: f"{v:.{p}f}"
    warn = lambda bad, txt: ("⚠ " if bad else "") + txt
    pos = [math.degrees(f32(0x0C + 12 * j)) * MOTOR_DIR[j] for j in J]
    tgt = [math.degrees(f32(0xA0 + 20 * j)) * MOTOR_DIR[j] for j in J]
    st = [u16(0x8A + 2 * j) for j in J]
    err = [d[0x92 + j] for j in J]
    age = [u16(0x84 + 2 * j) for j in J]
    mreg = [struct.unpack_from(MREG_FMT, d, 0x128 + MREG_LEN * j) for j in J]
    xyz = fk_xyz(*pos)
    joints = [
        ["Joint angle", "°", *[num(v) for v in pos]],
        ["Target angle", "°", *[num(v) for v in tgt]],
        ["Target − actual", "°", *[num(tgt[j] - pos[j]) for j in J]],
        ["Velocity", "rad/s", *[num(f32(0x10 + 12 * j) * MOTOR_DIR[j]) for j in J]],
        ["Speed limit (V_DES)", "rad/s", *[num(f32(0xA4 + 20 * j)) for j in J]],
        ["Torque", "N·m", *[warn(abs(f32(0x14 + 12 * j)) > 0.8 * MAX_TORQUE,
                                 num(f32(0x14 + 12 * j) * MOTOR_DIR[j], 2)) for j in J]],
        ["Status (ERR)", "", *[warn(err[j] >= 8, ERR_TEXT.get(err[j], str(err[j]))) for j in J]],
        ["Driver (MOSFET) temperature", "°C", *[warn(d[0x95 + j] >= 70, str(d[0x95 + j])) for j in J]],
        ["Coil temperature", "°C", *[warn(d[0x98 + j] >= 70, str(d[0x98 + j])) for j in J]],
        ["Feedback age", "ms", *[warn(age[j] >= 100, "never" if age[j] == 65535 else str(age[j])) for j in J]],
        ["State bits", "", *[warn(st[j] & 0x40C, _bits(st[j], STATE_BITS)) for j in J]],
        ["Mode (board)", "", *[MOTOR_MODE_TEXT.get(d[0x118 + j], str(d[0x118 + j])) for j in J]],
        ["Mode (motor reports)", "", *[MOTOR_MODE_TEXT.get(mreg[j][12], str(mreg[j][12])) for j in J]],
        ["Enable request", "", *["on" if d[0x11B + j] else "off" for j in J]],
        ["Feedback frames received", "", *[str(u32(0x30 + 4 * j)) for j in J]],
        ["Frames sent to the motor", "", *[str(u32(0x3C + 4 * j)) for j in J]],
        ["Motor position (motor frame)", "rad", *[num(f32(0x0C + 12 * j), 4) for j in J]],
    ]
    regs = [
        ["Acceleration (ACC)", "", *[num(m[0], 3) for m in mreg]],
        ["Deceleration (DEC)", "", *[num(m[1], 3) for m in mreg]],
        ["Max speed (MAX_SPD)", "", *[num(m[2], 3) for m in mreg]],
        ["Position loop KP (KP_APR)", "", *[f"{m[5]:g}" for m in mreg]],
        ["Position loop KI (KI_APR)", "", *[f"{m[6]:g}" for m in mreg]],
        ["Speed loop KP (KP_ASR)", "", *[f"{m[3]:g}" for m in mreg]],
        ["Speed loop KI (KI_ASR)", "", *[f"{m[4]:g}" for m in mreg]],
        ["CAN timeout", "", *[str(m[7]) for m in mreg]],
        ["Motor P_MAX / V_MAX / T_MAX", "", *[f"{m[8]:g} / {m[9]:g} / {m[10]:g}" for m in mreg]],
        ["Board P_MAX / V_MAX / T_MAX", "", *[f"{f32(0xDC + 12 * j):g} / {f32(0xE0 + 12 * j):g} / "
                                              f"{f32(0xE4 + 12 * j):g}" for j in J]],
        ["CAN ID / Master ID", "", *[f"0x{d[0x11E + j]:02X} / 0x{u16(0x112 + 2 * j):03X}" for j in J]],
        ["Registers read (MREG_KNOWN)", "", *[f"0x{m[11]:03X}" for m in mreg]],
    ]
    fw, sys_st, can_st = d[0:4], u16(0x90), d[0x9E]
    up = u32(0x04) // 1000
    board = [
        ["Port", "", bus.port],
        ["Firmware", "", f"{fw[3]}.{fw[2]}.{fw[1]}.{fw[0]}"],
        ["Up time", "", f"{up // 3600}:{up // 60 % 60:02d}:{up % 60:02d}"],
        ["Longest main loop (last s)", "µs", str(u32(0x08))],
        ["Board state", "", warn(sys_st & 0x02 or not sys_st & 0x08, _bits(sys_st, SYS_BITS))],
        ["Watchdog trips since reset", "", str(u32(0x80))],
        ["Watchdog timeout / action", "ms", f"{u16(0x10E)} / {WD_ACTION_TEXT.get(d[0x124], d[0x124])}"],
        ["Feedback timeout", "ms", str(u16(0x110))],
        ["Commands per motor", "Hz", str(u16(0x10C))],
        ["Reset flags (start-up)", "", f"0x{d[0x9F]:02X}"],
        ["Pen tip x, y, z (robot frame)", "cm", "—" if xyz is None else ", ".join(f"{v:.2f}" for v in xyz)],
        ["Pen tip x, y, z (your zero)", "cm", "—" if xyz is None else
         f"{xyz[0] - x_offset:.2f}, {xyz[1] - y_offset:.2f}, {xyz[2] - z_offset:.2f}"],
    ]
    comm = [
        ["CAN state", "", warn((can_st & 7) != 1, f"{CAN_STATE_TEXT.get(can_st & 7, can_st & 7)}, self-test "
                                                   f"{'passed' if can_st & 0x80 else 'FAILED'}")],
        ["CAN frames received / sent", "", f"{u32(0x48)} / {u32(0x4C)}"],
        ["CAN transmit / receive errors (TEC / REC)", "", f"{d[0x9B]} / {d[0x9C]}"],
        ["CAN error flags (EFLG)", "", f"0x{d[0x9D]:02X}"],
        ["CAN bus-off events", "", warn(u32(0x50), str(u32(0x50)))],
        ["CAN frames lost (overflow)", "", warn(u32(0x54), str(u32(0x54)))],
        ["CAN sends timed out / refused busy", "", f"{u32(0x58)} / {u32(0x5C)}"],
        ["USB packets OK / bad / answers / bytes dropped", "",
         f"{u32(0x60)} / {u32(0x64)} / {u32(0x68)} / {u32(0x6C)}"],
        ["RS-485 packets OK / bad / answers / bytes dropped", "",
         f"{u32(0x70)} / {u32(0x74)} / {u32(0x78)} / {u32(0x7C)}"],
    ]
    return [{"title": "Joints (live)", "cols": ["", "", "J1", "J2", "J3"], "rows": joints},
            {"title": "Motor settings (as last read from the motors)", "cols": ["", "", "J1", "J2", "J3"],
             "rows": regs},
            {"title": "Board", "cols": ["", "", ""], "rows": board},
            {"title": "Communication", "cols": ["", "", ""], "rows": comm}]


@app.route("/motor_data", methods=["GET", "POST"])
def motor_data():
    """All the board and motor data for feedback.html."""
    try:
        _require_bus()
        return jsonify(ok=True, motors_on=_expect_enabled and not estop, tables=board_report())
    except Exception as e:
        return jsonify(ok=False, error=str(e) if bus is not None else board_status["text"])


def serve():
    """Runs the server: connects the board in the background, serves the dashboard."""
    logging.getLogger("werkzeug").setLevel(logging.WARNING)       # no line per request
    threading.Thread(target=_board_watcher, daemon=True).start()
    app.run(host="127.0.0.1", port=SERVER_PORT, threaded=True, use_reloader=False)


if __name__ == "__main__":
    if sys.argv[1:2] == ["--set-password"] and len(sys.argv) == 3:     # python3 app.py --set-password NEW
        APP["settings_password_sha256"] = hashlib.sha256(sys.argv[2].encode()).hexdigest()
        _save_settings()
        sys.exit("Motor settings password changed (saved in settings.json)")
    print(f"Robot arm server: open http://127.0.0.1:{SERVER_PORT}/ in a browser")
    serve()
