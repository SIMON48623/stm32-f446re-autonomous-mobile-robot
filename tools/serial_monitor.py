#!/usr/bin/env python3
"""
STM32 AMR Serial Log Monitor & Analyzer
========================================
Reads debug printf output from USART1 (9600 baud, HC-04 Bluetooth) and displays
parsed system state in real-time.

Usage:
    python serial_monitor.py COM3
    python serial_monitor.py COM3 --log log.txt
    python serial_monitor.py COM3 --raw     # show raw lines only
    python serial_monitor.py --bt           # auto-detect Bluetooth COM port
    python serial_monitor.py --ble          # BLE mode (HC-04BLE direct connection)
    python serial_monitor.py --list         # list all COM ports

Debug tags parsed:
    [CTRL]       — Control task: pose, RPM, PWM, saturation
    [PLAN]       — Planning decisions: STUCK / VFH EMG / WALL / RECOVERY
    [PLAN_HB]    — Planning heartbeat: PERC valid, VFH state, commanded v/w
    [PERC_HB]    — Perception heartbeat: LiDAR scan state, DMA counters
    [PERC]       — Perception detail: point count, debounce, sof_timeout
    [APP_CTRL]   — Control init / velocity commands
    [APP_PERC]   — Perception init / LiDAR start events
    [APP_PLAN]   — Planning init events
    [LIDAR_DBG]  — LiDAR driver debug
    [FATAL]      — Fatal errors (stack overflow etc.)
"""

import sys
import re
import time
import argparse
import os
from datetime import datetime

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print("ERROR: pyserial not installed. Run: pip install pyserial")
    sys.exit(1)

# Optional BLE support
try:
    import asyncio
    from bleak import BleakClient, BleakScanner
    HAS_BLE = True
except ImportError:
    HAS_BLE = False


# ── ANSI colors for terminal ──
class C:
    RESET   = "\033[0m"
    RED     = "\033[91m"
    GREEN   = "\033[92m"
    YELLOW  = "\033[93m"
    BLUE    = "\033[94m"
    MAGENTA = "\033[95m"
    CYAN    = "\033[96m"
    GRAY    = "\033[90m"
    BOLD    = "\033[1m"


TAG_COLORS = {
    "CTRL":      C.CYAN,
    "PLAN":      C.GREEN,
    "PLAN_HB":   C.GREEN,
    "PERC_HB":   C.YELLOW,
    "PERC":      C.YELLOW,
    "APP_CTRL":  C.BLUE,
    "APP_PERC":  C.MAGENTA,
    "APP_PLAN":  C.GREEN,
    "LIDAR_DBG": C.GRAY,
    "LIDAR_TEST": C.GRAY,
    "LIDAR":      C.MAGENTA + C.BOLD,
    "FATAL":     C.RED + C.BOLD,
    "WF":        C.MAGENTA,
    "WF_ANG":    C.MAGENTA,
    "WF_INIT":   C.MAGENTA,
}


# ── BLE Constants (HC-04BLE UART) ──
BLE_HC04_ADDR = "C4:24:08:13:0E:69"
BLE_UART_CHAR = "0000ffe1-0000-1000-8000-00805f9b34fb"


# ── Parsed state (latest values) ──
class SystemState:
    def __init__(self):
        self.reset()

    def reset(self):
        # Control
        self.pose_x_mm = None
        self.pose_y_mm = None
        self.pose_theta_deg = None
        self.rpm_left_cur = None
        self.rpm_right_cur = None
        self.rpm_left_tgt = None
        self.rpm_right_tgt = None
        self.pwm_left = None
        self.pwm_right = None
        self.sat_left = None
        self.sat_right = None
        self.ctrl_active = None

        # Planning
        self.plan_mode = None       # STUCK / VFH_EMG / WALL / RECOVERY / PERC_INVALID
        self.plan_v_mms = None
        self.plan_w_x100 = None
        self.wall_dist = None
        self.fwd_min = None
        self.vfh_best = None
        self.d0 = None
        self.d90 = None
        self.d180 = None
        self.d270 = None
        self.wf_wall = None
        self.wf_fwd = None

        # Perception
        self.perc_valid = None
        self.perc_debounce = None
        self.perc_ok = None
        self.perc_fail = None
        self.perc_pts = None
        self.lidar_scan = None
        self.dma_cb = None
        self.parse_ok = None
        self.parse_fail = None
        self.sof_timeout = None

        # Events
        self.last_fatal = None
        self.last_event = None
        self.event_time = None


STATE = SystemState()


# ── Regex patterns for parsing ──

# [CTRL] x=123 y=-45 th=1.2deg | cur=12.3/13.4 rpm tgt=15.0/15.0 pwm=500/510 sat=0/0 act=1
RE_CTRL = re.compile(
    r"\[CTRL\]\s+"
    r"x=(-?\d+)\s+y=(-?\d+)\s+th=(-?\d+)\.(\d+)deg\s+\|\s+"
    r"cur=(-?\d+)\.(\d+)/(-?\d+)\.(\d+)\s+rpm\s+"
    r"tgt=(-?\d+)\.(\d+)/(-?\d+)\.(\d+)\s+"
    r"pwm=(-?\d+)/(-?\d+)\s+sat=(\d+)/(\d+)\s+act=(\d+)"
)

# [PLAN] STUCK: rotating in place (CCW)
RE_PLAN_STUCK = re.compile(r"\[PLAN\]\s+STUCK:")

# [PLAN] VFH EMG: v=50 w=23 best=12
RE_PLAN_VFH = re.compile(
    r"\[PLAN\]\s+VFH EMG:\s+v=(-?\d+)\s+w=(-?\d+)\s+best=(\d+)"
)

# [PLAN] WALL: v=70 w=5 | wall=320 fwd=400 ...
RE_PLAN_WALL = re.compile(
    r"\[PLAN\]\s+WALL:\s+v=(-?\d+)\s+w=(-?\d+)\s+\|\s+wall=(-?\d+)\s+fwd=(-?\d+)"
)

# [PLAN] RECOVERY ramp: step=3/7 v=45
RE_PLAN_RECOVERY = re.compile(
    r"\[PLAN\]\s+RECOVERY ramp:\s+step=(\d+)/(\d+)\s+v=(-?\d+)"
)

# [PLAN] PERC INVALID: safe creep v=30
RE_PLAN_PERC_INVALID = re.compile(
    r"\[PLAN\]\s+PERC INVALID:\s+safe creep v=(-?\d+)"
)

# [PLAN_HB] PERC.valid=1 deb=3 ok=100 fail=5 | VFH v=50 w=12 best=8 | Cmd v=70 w=5 | PWM_sat=0 ramp=0/7 | D0=300 D90=450 D180=600 D270=500 | WFwall=320 WFfwd=400
RE_PLAN_HB = re.compile(
    r"\[PLAN_HB\]\s+"
    r"PERC\.valid=(\d+)\s+deb=(\d+)\s+ok=(\d+)\s+fail=(\d+)\s+\|\s+"
    r"VFH\s+v=(-?\d+)\s+w=(-?\d+)\s+best=(-?\d+)\s+\|\s+"
    r"Cmd\s+v=(-?\d+)\s+w=(-?\d+)\s+\|\s+"
    r"PWM_sat=(\d+)\s+ramp=(\d+)/(\d+)\s+\|\s+"
    r"D0=(\d+)\s+D90=(\d+)\s+D180=(\d+)\s+D270=(\d+)\s+\|\s+"
    r"WFwall=(-?\d+)\s+WFfwd=(-?\d+)"
)

# [PERC_HB] scan=1 dma_cb=100 ok=95 fail=5 dma_err=0 uart_err=0
RE_PERC_HB = re.compile(
    r"\[PERC_HB\]\s+scan=(\d+)\s+dma_cb=(\d+)\s+ok=(\d+)\s+fail=(\d+)"
    r"\s+dma_err=(\d+)\s+uart_err=([0-9a-fA-F]+)"
)

# [PERC] pts=200 valid=1 deb=3 ok=100 fail=5 sof_to=0 q_ovf=0
RE_PERC = re.compile(
    r"\[PERC\]\s+pts=(\d+)\s+valid=(\d+)\s+deb=(\d+)\s+ok=(\d+)\s+fail=(\d+)"
    r"\s+sof_to=(\d+)\s+q_ovf=(\d+)"
)

# [FATAL] Stack overflow in task: xxx
RE_FATAL = re.compile(r"\[FATAL\]\s+(.+)")

# Generic tag extractor
RE_TAG = re.compile(r"\[(\w+)\]")


def parse_line(line: str):
    """Parse a single log line and update system state."""
    ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]

    # Extract tag for coloring
    tag_match = RE_TAG.search(line)
    tag = tag_match.group(1) if tag_match else ""

    # ── Control ──
    m = RE_CTRL.search(line)
    if m:
        STATE.pose_x_mm = int(m.group(1))
        STATE.pose_y_mm = int(m.group(2))
        STATE.pose_theta_deg = int(m.group(3)) + int(m.group(4)) / 10.0
        if int(m.group(3)) < 0:
            STATE.pose_theta_deg = int(m.group(3)) - int(m.group(4)) / 10.0
        STATE.rpm_left_cur = int(m.group(5)) + int(m.group(6)) / 10.0
        if int(m.group(5)) < 0:
            STATE.rpm_left_cur = int(m.group(5)) - int(m.group(6)) / 10.0
        STATE.rpm_right_cur = int(m.group(7)) + int(m.group(8)) / 10.0
        if int(m.group(7)) < 0:
            STATE.rpm_right_cur = int(m.group(7)) - int(m.group(8)) / 10.0
        STATE.rpm_left_tgt = int(m.group(9)) + int(m.group(10)) / 10.0
        if int(m.group(9)) < 0:
            STATE.rpm_left_tgt = int(m.group(9)) - int(m.group(10)) / 10.0
        STATE.rpm_right_tgt = int(m.group(11)) + int(m.group(12)) / 10.0
        if int(m.group(11)) < 0:
            STATE.rpm_right_tgt = int(m.group(11)) - int(m.group(12)) / 10.0
        STATE.pwm_left = int(m.group(13))
        STATE.pwm_right = int(m.group(14))
        STATE.sat_left = int(m.group(15))
        STATE.sat_right = int(m.group(16))
        STATE.ctrl_active = int(m.group(17))

    # ── Planning ──
    if RE_PLAN_STUCK.search(line):
        STATE.plan_mode = "STUCK"
        STATE.last_event = "STUCK — rotating CCW"
        STATE.event_time = ts

    m = RE_PLAN_VFH.search(line)
    if m:
        STATE.plan_mode = "VFH_EMG"
        STATE.plan_v_mms = int(m.group(1))
        STATE.plan_w_x100 = int(m.group(2))
        STATE.vfh_best = int(m.group(3))
        STATE.last_event = f"VFH EMG: v={STATE.plan_v_mms} w={STATE.plan_w_x100} best={STATE.vfh_best}"
        STATE.event_time = ts

    m = RE_PLAN_WALL.search(line)
    if m:
        STATE.plan_mode = "WALL"
        STATE.plan_v_mms = int(m.group(1))
        STATE.plan_w_x100 = int(m.group(2))
        STATE.wall_dist = int(m.group(3))
        STATE.fwd_min = int(m.group(4))

    m = RE_PLAN_RECOVERY.search(line)
    if m:
        STATE.plan_mode = "RECOVERY"
        STATE.last_event = f"Recovery ramp: {m.group(1)}/{m.group(2)} v={m.group(3)}"
        STATE.event_time = ts

    if RE_PLAN_PERC_INVALID.search(line):
        STATE.plan_mode = "PERC_INVALID"
        STATE.last_event = "PERC INVALID — safe creep"
        STATE.event_time = ts

    # ── Planning heartbeat ──
    m = RE_PLAN_HB.search(line)
    if m:
        STATE.perc_valid = int(m.group(1))
        STATE.perc_debounce = int(m.group(2))
        STATE.perc_ok = int(m.group(3))
        STATE.perc_fail = int(m.group(4))
        STATE.d0 = int(m.group(13))
        STATE.d90 = int(m.group(14))
        STATE.d180 = int(m.group(15))
        STATE.d270 = int(m.group(16))
        STATE.wf_wall = int(m.group(17))
        STATE.wf_fwd = int(m.group(18))

    # ── Perception ──
    m = RE_PERC_HB.search(line)
    if m:
        STATE.lidar_scan = int(m.group(1))
        STATE.dma_cb = int(m.group(2))
        STATE.parse_ok = int(m.group(3))
        STATE.parse_fail = int(m.group(4))

    m = RE_PERC.search(line)
    if m:
        STATE.perc_pts = int(m.group(1))
        STATE.perc_valid = int(m.group(2))
        STATE.perc_debounce = int(m.group(3))
        STATE.perc_ok = int(m.group(4))
        STATE.perc_fail = int(m.group(5))
        STATE.sof_timeout = int(m.group(6))

    # ── Fatal ──
    m = RE_FATAL.search(line)
    if m:
        STATE.last_fatal = m.group(1)
        STATE.last_event = f"FATAL: {m.group(1)}"
        STATE.event_time = ts

    return tag


def colorize_line(line: str, tag: str) -> str:
    """Apply ANSI color based on tag."""
    color = TAG_COLORS.get(tag, "")
    if not color:
        return line
    return f"{color}{line}{C.RESET}"


def print_status_bar():
    """Print a compact status summary line."""
    s = STATE
    parts = []

    # Pose
    if s.pose_x_mm is not None:
        parts.append(f"Pose: ({s.pose_x_mm},{s.pose_y_mm})mm {s.pose_theta_deg:.1f}deg")

    # Plan mode
    if s.plan_mode:
        mode_color = C.RED if s.plan_mode in ("STUCK", "PERC_INVALID") else C.GREEN
        parts.append(f"{mode_color}Mode:{s.plan_mode}{C.RESET}")

    # Speed
    if s.plan_v_mms is not None:
        parts.append(f"v={s.plan_v_mms}mm/s w={s.plan_w_x100}")

    # Wall
    if s.wall_dist is not None:
        parts.append(f"wall={s.wall_dist}mm fwd={s.fwd_min}mm")

    # LiDAR directions + WF diagnostics
    if s.d0 is not None:
        parts.append(f"D:{s.d0}/{s.d90}/{s.d180}/{s.d270}")
    if s.wf_wall is not None:
        parts.append(f"WF:w={s.wf_wall} f={s.wf_fwd}")

    # Motor
    if s.rpm_left_cur is not None:
        parts.append(f"RPM:{s.rpm_left_cur:.1f}/{s.rpm_right_cur:.1f}")

    # PWM saturation
    if s.sat_left is not None and (s.sat_left > 0 or s.sat_right > 0):
        parts.append(f"{C.RED}SAT:{s.sat_left}/{s.sat_right}{C.RESET}")

    # Perception
    if s.perc_valid is not None:
        v_color = C.GREEN if s.perc_valid else C.RED
        parts.append(f"{v_color}PERC:{s.perc_valid}{C.RESET} deb={s.perc_debounce}")

    if parts:
        print(f"  {C.GRAY}--- {' | '.join(parts)} ---{C.RESET}")


def find_bluetooth_port():
    """Find a likely Bluetooth SPP COM port (HC-04 / HC-05 / HC-06)."""
    ports = serial.tools.list_ports.comports()
    bt_ports = []
    for p in ports:
        desc = p.description.lower()
        # Match English and Chinese descriptors
        is_bt = ("bluetooth" in desc or "hc-04" in desc or "hc-05" in desc or "hc-06" in desc
                 or "蓝牙" in desc or "标准串行" in desc or "standard serial" in desc)
        if is_bt:
            bt_ports.append(p)
    # HC-04 often creates two COM ports; prefer the lower-numbered one (usually outgoing)
    if bt_ports:
        bt_ports.sort(key=lambda p: p.device)
        return bt_ports[0]
    return None


def list_serial_ports():
    """List available serial ports, highlighting Bluetooth devices."""
    ports = serial.tools.list_ports.comports()
    if not ports:
        print("No serial ports found.")
        return
    bt_found = False
    for p in ports:
        desc_lower = p.description.lower()
        is_bt = ("bluetooth" in desc_lower or "hc-04" in desc_lower or "hc-05" in desc_lower
                 or "hc-06" in desc_lower or "蓝牙" in desc_lower or "标准串行" in desc_lower)
        if is_bt:
            bt_found = True
            print(f"  {C.GREEN}{p.device}{C.RESET}  {p.description}  {C.BOLD}<< BLUETOOTH{C.RESET}")
        else:
            print(f"  {p.device}  {p.description}")
    if not bt_found:
        print(f"\n  {C.YELLOW}Hint: No Bluetooth COM port detected. Is HC-04 paired?{C.RESET}")
        print(f"  On Windows: Settings → Bluetooth → Add device → pair HC-04")
        print(f"  Then check Device Manager → Ports (COM & LPT) for new COM port.\n")


class BleLineReader:
    """Wrap a BLE notify stream into a line-based read interface."""
    def __init__(self, address=BLE_HC04_ADDR, char_uuid=BLE_UART_CHAR):
        self.address = address
        self.char_uuid = char_uuid
        self._buffer = b""
        self._lines = []

    def notify_handler(self, sender, data):
        self._buffer += data
        while b"\n" in self._buffer:
            idx = self._buffer.index(b"\n") + 1
            self._lines.append(self._buffer[:idx])
            self._buffer = self._buffer[idx:]

    def readline(self):
        if self._lines:
            return self._lines.pop(0)
        return b""


def main():
    parser = argparse.ArgumentParser(
        description="STM32 AMR Serial Log Monitor",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__,
    )
    parser.add_argument("port", nargs="?", help="COM port (e.g. COM3)")
    parser.add_argument("--baud", type=int, default=9600, help="Baud rate (default: 9600)")
    parser.add_argument("--bt", action="store_true", help="Auto-detect Bluetooth COM port (HC-04)")
    parser.add_argument("--ble", action="store_true", help="BLE mode: connect directly to HC-04BLE")
    parser.add_argument("--log", type=str, help="Log to file")
    parser.add_argument("--raw", action="store_true", help="Raw mode: show lines without status bar")
    parser.add_argument("--no-color", action="store_true", help="Disable ANSI colors")
    parser.add_argument("--list", action="store_true", help="List available COM ports")

    args = parser.parse_args()

    if args.list:
        list_serial_ports()
        return

    # Auto-detect Bluetooth COM port
    if args.bt:
        bt_port = find_bluetooth_port()
        if bt_port:
            print(f"{C.GREEN}Bluetooth device found: {bt_port.device} — {bt_port.description}{C.RESET}")
            args.port = bt_port.device
        else:
            print(f"{C.RED}ERROR: No Bluetooth COM port detected.{C.RESET}")
            list_serial_ports()
            return

    # ── BLE mode (no COM port needed) ──
    if args.ble:
        if not HAS_BLE:
            print(f"{C.RED}ERROR: bleak not installed. Run: pip install bleak{C.RESET}")
            return
        print(f"{C.BOLD}STM32 AMR Monitor{C.RESET} — HC-04BLE (BLE UART)")
        print(f"Press Ctrl+C to stop.\n")
        line_count = 0
        log_file = open(args.log, "w", encoding="utf-8") if args.log else None
        if args.log:
            print(f"Logging to: {args.log}")

        reader = BleLineReader()

        async def ble_main():
            nonlocal line_count
            async with BleakClient(BLE_HC04_ADDR) as client:
                print(f"  Connected: {client.is_connected}")
                await client.start_notify(BLE_UART_CHAR, reader.notify_handler)
                while True:
                    raw = reader.readline()
                    if raw:
                        try:
                            line = raw.decode("utf-8", errors="replace").rstrip("\r\n")
                        except Exception:
                            continue
                        if not line:
                            continue
                        line_count += 1
                        ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]
                        tag = parse_line(line)
                        colored = colorize_line(line, tag)
                        print(f"{C.GRAY}{ts}{C.RESET} {colored}")
                        if not args.raw and line_count % 5 == 0:
                            print_status_bar()
                        if log_file:
                            log_file.write(f"{ts} {line}\n")
                            log_file.flush()
                        if tag == "FATAL":
                            print(f"\n{C.RED}{C.BOLD}!!! FATAL ERROR DETECTED !!!{C.RESET}\n")
                    else:
                        await asyncio.sleep(0.01)

        try:
            asyncio.run(ble_main())
        except KeyboardInterrupt:
            print(f"\n\n{C.YELLOW}Stopped. {line_count} lines received.{C.RESET}")
        finally:
            if log_file:
                log_file.close()
        return

    if not args.port:
        list_serial_ports()
        print(f"\nUsage: python serial_monitor.py COM3")
        print(f"   or: python serial_monitor.py --bt")
        print(f"   or: python serial_monitor.py --ble")
        return

    # Disable colors if requested or not a terminal
    if args.no_color or not sys.stdout.isatty():
        for attr in dir(C):
            if not attr.startswith("_"):
                setattr(C, attr, "")

    # Open serial port
    try:
        ser = serial.Serial(args.port, args.baud, timeout=1)
    except serial.SerialException as e:
        print(f"ERROR: Cannot open {args.port}: {e}")
        return

    # Open log file if requested
    log_file = None
    if args.log:
        log_file = open(args.log, "w", encoding="utf-8")
        print(f"Logging to: {args.log}")

if __name__ == "__main__":
    main()
