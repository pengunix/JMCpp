#!/usr/bin/env python3
"""
Unitree IM6014 (N6014B-12.6) Serial Protocol Tool
Reverse-engineered from Unitree Motor Assistant V1.3.7 (UnitreeMotorSDK.dll).

Zero external dependencies on Linux (uses stdlib termios + TCSETS2/BOTHER for
arbitrary high baud rates like 6 Mbps / 4 Mbps). Falls back to pyserial on Windows.

Commands:
  scan           : Scan bus (IDs 0-14) and query status + Boot/App versions
  version        : Query Boot & App firmware version (Ask_Version)
  change-id      : Change motor ID persistently in flash (Change_ID_Safe)
  high-precision : Configure high-precision power-on position / zero point (OutPosRotorCal)
  factory-mode   : Restore default factory power-on position mode (OutPosRotorCal, stroke=0)
  reset          : Soft-reboot motor (wire_mode=7)
"""

import argparse
import math
import os
import re
import struct
import sys
import time
from typing import Optional, Tuple

# Protocol constants for IM6014 (N6014B-12.6 / TypeSubCyc2026)
DEFAULT_PORT = "/dev/ttyACM2"
DEFAULT_BAUD = 6_000_000
GEAR_RATIO = 38.0 / 3.0  # 12.666666666666666
POS_SCALE_ROTOR = 32768.0 / (2.0 * math.pi)  # 5215.189175235227 counts/rad
BROADCAST_ID = 15
MAX_MOTOR_ID = 14
APP_RX_LEN = 26


# ----------------------------------------------------------------------
# STM32 Hardware CRC-32/MPEG-2 (32-bit LE words fed MSB-first)
# ----------------------------------------------------------------------
def _build_crc32_table():
    table = []
    for i in range(256):
        c = i << 24
        for _ in range(8):
            c = ((c << 1) ^ 0x04C11DB7) & 0xFFFFFFFF if (c & 0x80000000) else (c << 1) & 0xFFFFFFFF
        table.append(c)
    return table


_CRC32_TABLE = _build_crc32_table()


def stm32_crc32_mpeg2(data: bytes) -> int:
    """
    STM32 hardware CRC-32/MPEG-2 over 32-bit little-endian words fed MSB-first
    (byte order [3, 2, 1, 0, 7, 6, 5, 4, ...]).
    Matches UnitreeMotorSDK.dll::CRC32_MPEG2 (FUN_231a0c0b0 / FUN_231a0c140).
    """
    if len(data) % 4 != 0:
        raise ValueError(f"CRC input length must be a multiple of 4, got {len(data)}")
    crc = 0xFFFFFFFF
    for i in range(0, len(data), 4):
        for b in (data[i + 3], data[i + 2], data[i + 1], data[i]):
            crc = ((crc << 8) & 0xFFFFFFFF) ^ _CRC32_TABLE[((crc >> 24) ^ b) & 0xFF]
    return crc


def hex_dump(data: bytes) -> str:
    return " ".join(f"{b:02X}" for b in data)


def clamp_i16(val: float) -> int:
    if val < -32768.0:
        return -32768
    if val > 32767.0:
        return 32767
    return int(val)  # truncates toward zero, matching C/x86 cvttsd2si


def parse_angle(expr: str, unit: str) -> float:
    """Parse angle string like '0', '360', '2pi', '-1.5pi', '6.283' into radians."""
    s = expr.strip().lower().replace(" ", "")
    m = re.fullmatch(r"([+-]?(?:\d+(?:\.\d*)?|\.\d+)?)pi", s)
    if m:
        coeff_str = m.group(1)
        if coeff_str in ("", "+"):
            coeff = 1.0
        elif coeff_str == "-":
            coeff = -1.0
        else:
            coeff = float(coeff_str)
        return coeff * math.pi
    val = float(s)
    return math.radians(val) if unit == "deg" else val


# ----------------------------------------------------------------------
# Zero-dependency Linux Serial Port (termios2 / BOTHER) + Windows fallback
# ----------------------------------------------------------------------
class RawLinuxSerial:
    """Pure-stdlib Linux serial port supporting arbitrary baud rates via TCSETS2."""

    TCGETS2 = 0x802C542A
    TCSETS2 = 0x402C542B
    CBAUD = 0o010017
    BOTHER = 0o010000
    _TERMIOS2_FMT = "<IIIIB19sII"

    def __init__(self, port: str, baudrate: int):
        import fcntl
        import select
        import termios

        self._fcntl = fcntl
        self._select = select
        self._termios = termios
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            self._configure(baudrate)
        except Exception:
            os.close(self.fd)
            self.fd = -1
            raise

    def _configure(self, baudrate: int) -> None:
        termios = self._termios
        attrs = termios.tcgetattr(self.fd)
        # Raw 8N1, no flow control, no echo/canonical processing
        attrs[0] = 0  # iflag
        attrs[1] = 0  # oflag
        attrs[2] = (
            (attrs[2] & ~(termios.CSIZE | termios.PARENB | termios.PARODD | termios.CSTOPB | getattr(termios, "CRTSCTS", 0o20000000000)))
            | termios.CS8
            | termios.CREAD
            | termios.CLOCAL
        )
        attrs[3] = 0  # lflag
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)

        # Apply arbitrary baud rate via Linux termios2 (BOTHER)
        buf = bytearray(struct.calcsize(self._TERMIOS2_FMT))
        self._fcntl.ioctl(self.fd, self.TCGETS2, buf, True)
        c_iflag, c_oflag, c_cflag, c_lflag, c_line, c_cc, _ispeed, _ospeed = struct.unpack(self._TERMIOS2_FMT, buf)
        c_cflag = (c_cflag & ~self.CBAUD) | self.BOTHER
        packed = struct.pack(
            self._TERMIOS2_FMT,
            c_iflag,
            c_oflag,
            c_cflag,
            c_lflag,
            c_line,
            c_cc,
            baudrate,
            baudrate,
        )
        self._fcntl.ioctl(self.fd, self.TCSETS2, packed)
        termios.tcflush(self.fd, termios.TCIOFLUSH)

    def reset_buffers(self) -> None:
        self._termios.tcflush(self.fd, self._termios.TCIOFLUSH)

    def write_all(self, data: bytes) -> None:
        view = memoryview(data)
        total = 0
        while total < len(data):
            _, wlist, _ = self._select.select([], [self.fd], [], 1.0)
            if not wlist:
                raise TimeoutError("Serial write timed out")
            n = os.write(self.fd, view[total:])
            total += n
        self._termios.tcdrain(self.fd)

    def read_exact(self, n: int, timeout_s: float) -> bytes:
        deadline = time.monotonic() + timeout_s
        buf = bytearray()
        while len(buf) < n:
            rem = deadline - time.monotonic()
            if rem <= 0:
                break
            rlist, _, _ = self._select.select([self.fd], [], [], rem)
            if not rlist:
                break
            try:
                chunk = os.read(self.fd, n - len(buf))
            except BlockingIOError:
                continue
            if not chunk:
                break
            buf.extend(chunk)
        return bytes(buf)

    def close(self) -> None:
        if self.fd >= 0:
            os.close(self.fd)
            self.fd = -1


class PySerialWrapper:
    """Fallback wrapper using pyserial (e.g. on Windows)."""

    def __init__(self, port: str, baudrate: int):
        import serial

        self.ser = serial.Serial(
            port=port,
            baudrate=baudrate,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=0.1,
        )

    def reset_buffers(self) -> None:
        self.ser.reset_input_buffer()
        self.ser.reset_output_buffer()

    def write_all(self, data: bytes) -> None:
        self.ser.write(data)
        self.ser.flush()

    def read_exact(self, n: int, timeout_s: float) -> bytes:
        deadline = time.monotonic() + timeout_s
        buf = bytearray()
        while len(buf) < n:
            rem = deadline - time.monotonic()
            if rem <= 0:
                break
            self.ser.timeout = rem
            chunk = self.ser.read(n - len(buf))
            if not chunk:
                break
            buf.extend(chunk)
        return bytes(buf)

    def close(self) -> None:
        if self.ser and self.ser.is_open:
            self.ser.close()


def open_serial(port: str, baudrate: int):
    if sys.platform.startswith("linux"):
        return RawLinuxSerial(port, baudrate)
    return PySerialWrapper(port, baudrate)


# ----------------------------------------------------------------------
# IM6014 Protocol Client
# ----------------------------------------------------------------------
class IM6014Client:
    def __init__(self, port: str = DEFAULT_PORT, baud: int = DEFAULT_BAUD, verbose: bool = False):
        self.port = port
        self.baud = baud
        self.verbose = verbose
        # 4-byte host provenance tag (byte 0 = 0x19 for PC SDK tool)
        self.host_tag = bytes([0x19, 0x00, 0x00, 0x00])
        self.ser = open_serial(port, baud)

    def close(self) -> None:
        if self.ser is not None:
            self.ser.close()

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()

    # ------------------------------------------------------------------
    # Low-level framing
    # ------------------------------------------------------------------
    def _send_recv(self, tx: bytes, expected_rx: int, timeout_s: float = 0.1) -> bytes:
        self.ser.reset_buffers()
        if self.verbose:
            print(f"  TX ({len(tx):2d}B): {hex_dump(tx)}")
        self.ser.write_all(tx)
        if expected_rx <= 0:
            return b""
        rx = self.ser.read_exact(expected_rx, timeout_s)
        if self.verbose:
            print(f"  RX ({len(rx):2d}B): {hex_dump(rx) if rx else '<timeout>'}")
        return rx

    @staticmethod
    def build_app_tx(
        motor_id: int,
        wire_mode: int,
        timeout_flag: int = 0,
        tau: int = 0,
        dq: int = 0,
        q: int = 0,
        kp: int = 0,
        kd: int = 0,
    ) -> bytes:
        """Build 20-byte App protocol TX frame (FUN_231a21180)."""
        mode_byte = ((timeout_flag & 1) << 7) | ((wire_mode & 0x07) << 4) | (motor_id & 0x0F)
        body = struct.pack(
            "<BBBBhhiHH",
            0xFE,
            0xEE,
            mode_byte,
            0x00,
            tau,
            dq,
            q,
            kp & 0xFFFF,
            kd & 0xFFFF,
        )
        crc = stm32_crc32_mpeg2(body)
        return body + struct.pack("<I", crc)

    @staticmethod
    def parse_app_rx(rx: bytes) -> dict:
        """Validate and parse 26-byte App protocol RX frame (FUN_231a1f850)."""
        if len(rx) != APP_RX_LEN:
            raise RuntimeError(f"Unexpected App RX length: {len(rx)} (expected {APP_RX_LEN})")
        if rx[0] != 0xFC or rx[1] != 0xEE:
            raise RuntimeError(f"Bad App RX header: {rx[:2].hex()}")
        rx_crc = struct.unpack_from("<I", rx, 22)[0]
        calc_crc = stm32_crc32_mpeg2(rx[2:22])
        if rx_crc != calc_crc:
            raise RuntimeError(f"App RX CRC mismatch: got 0x{rx_crc:08X}, expected 0x{calc_crc:08X}")
        mode_byte = rx[2]
        temp_drv = struct.unpack_from("<b", rx, 3)[0]
        temp_wind = rx[4]
        voltage_raw = rx[5]
        tau_raw, dq_raw, q_raw, err_code = struct.unpack_from("<hhiI", rx, 6)
        status_word = struct.unpack_from("<H", rx, 18)[0]
        warn_code = rx[20]
        return {
            "id": mode_byte & 0x0F,
            "wire_mode": (mode_byte >> 4) & 0x07,
            "timeout_flag": (mode_byte >> 7) & 1,
            "marker": rx[3],
            "temp_driver": temp_drv,
            "temp_winding": temp_wind,
            "voltage_raw": voltage_raw,
            "tau_raw": tau_raw,
            "dq_raw": dq_raw,
            "q_raw": q_raw,
            "pos_out_rad": q_raw / (POS_SCALE_ROTOR * GEAR_RATIO),
            "error_code": err_code,
            "status_word": status_word,
            "warning_code": warn_code,
            "raw": rx,
        }

    @staticmethod
    def build_boot_tx(
        motor_id: int,
        len_code: int,
        cmd: int,
        sector: int,
        address: int,
        payload: bytes,
    ) -> Tuple[bytes, int]:
        """Build Bootloader TX frame (FUN_231a1de70). Returns (tx_bytes, expected_rx_len)."""
        if not (0 <= motor_id <= 15):
            raise ValueError("motor_id out of range 0..15")
        if not (0 <= len_code <= 15):
            raise ValueError("len_code out of range 0..15")
        if not (0 <= address <= 0x3FFF):
            raise ValueError("address out of range 0..0x3FFF")
        if not (0 <= sector <= 3):
            raise ValueError("sector out of range 0..3")

        payload_len = 8 if len_code < 8 else (1 << (len_code - 4))
        expected_rx = 26 if len_code < 8 else (payload_len + 18)
        if len(payload) < payload_len:
            payload = payload + bytes(payload_len - len(payload))
        else:
            payload = payload[:payload_len]

        b2 = 0xF0 | (motor_id & 0x0F)
        hdr_word = (
            b2
            | ((cmd & 0x0F) << 8)
            | ((len_code & 0x0F) << 12)
            | ((address & 0x3FFF) << 16)
            | ((sector & 0x03) << 30)
        )
        body = struct.pack("<BBBBI", 0xFE, 0xEE, b2, 0x00, hdr_word) + payload
        crc = stm32_crc32_mpeg2(body)
        return body + struct.pack("<I", crc), expected_rx

    @staticmethod
    def parse_boot_rx(rx: bytes, expected_len: int) -> dict:
        """Validate and parse Bootloader RX frame (FUN_231a1f390)."""
        if len(rx) != expected_len:
            raise RuntimeError(f"Unexpected Boot RX length: {len(rx)} (expected {expected_len})")
        if rx[0] != 0xFC or rx[1] != 0xEE:
            raise RuntimeError(f"Bad Boot RX header: {rx[:2].hex()}")
        rx_crc = struct.unpack_from("<I", rx, len(rx) - 4)[0]
        calc_crc = stm32_crc32_mpeg2(rx[2 : len(rx) - 4])
        if rx_crc != calc_crc:
            raise RuntimeError(f"Boot RX CRC mismatch: got 0x{rx_crc:08X}, expected 0x{calc_crc:08X}")
        b2, b3 = rx[2], rx[3]
        addr_sec = struct.unpack_from("<H", rx, 4)[0]
        len_code = (b3 >> 4) & 0x0F
        payload_len = 8 if len_code < 8 else (1 << (len_code - 4))
        return {
            "id": b2 & 0x0F,
            "ack_ok": (b2 >> 7) & 1,
            "cmd": b3 & 0x0F,
            "len_code": len_code,
            "address": addr_sec & 0x3FFF,
            "sector": (addr_sec >> 14) & 0x03,
            "payload": rx[6 : 6 + payload_len],
            "raw": rx,
        }

    def boot_cmd(
        self,
        motor_id: int,
        len_code: int,
        cmd: int,
        sector: int,
        address: int,
        payload: bytes,
        timeout_s: float = 0.1,
    ) -> dict:
        tx, expected_rx = self.build_boot_tx(motor_id, len_code, cmd, sector, address, payload)
        rx = self._send_recv(tx, expected_rx, timeout_s=timeout_s)
        if not rx:
            raise TimeoutError(f"No Boot RX for id={motor_id} cmd={cmd} addr=0x{address:04X}")
        res = self.parse_boot_rx(rx, expected_rx)
        if res["id"] != motor_id:
            raise RuntimeError(f"Boot RX ID mismatch: got {res['id']}, expected {motor_id}")
        if res["len_code"] != len_code or res["cmd"] != cmd:
            raise RuntimeError(f"Boot RX cmd/len mismatch: {res}")
        if res["sector"] != sector or res["address"] != address:
            raise RuntimeError(f"Boot RX sec/addr mismatch: {res}")
        if res["ack_ok"] != 1:
            raise RuntimeError(f"Boot RX ACK bit=0 (rejected): {res}")
        return res

    # ------------------------------------------------------------------
    # High-level IM6014 commands
    # ------------------------------------------------------------------
    def query_status(self, motor_id: int, timeout_s: float = 0.05) -> Optional[dict]:
        """Send zero-torque Stop/Idle frame (wire_mode=0) to safely read feedback."""
        tx = self.build_app_tx(motor_id, wire_mode=0)
        rx = self._send_recv(tx, APP_RX_LEN, timeout_s=timeout_s)
        if len(rx) != APP_RX_LEN:
            return None
        fb = self.parse_app_rx(rx)
        if fb["id"] != motor_id:
            return None
        return fb

    def ask_version(self, motor_id: int, timeout_s: float = 0.1) -> Optional[dict]:
        """Query Boot and App firmware version (wire_mode=6, tau=-512)."""
        tx = self.build_app_tx(motor_id, wire_mode=6, tau=-512)
        rx = self._send_recv(tx, APP_RX_LEN, timeout_s=timeout_s)
        if len(rx) != APP_RX_LEN:
            return None
        fb = self.parse_app_rx(rx)
        if fb["id"] != motor_id or rx[3] != 0x80:
            return None
        app_minor, app_major, boot_minor, boot_major = rx[10], rx[11], rx[12], rx[13]
        return {
            "id": fb["id"],
            "boot_major": boot_major,
            "boot_minor": boot_minor,
            "app_major": app_major,
            "app_minor": app_minor,
            "boot_str": f"{boot_major:02X}.{boot_minor:02X}",
            "app_str": f"{app_major:02X}.{app_minor:02X}",
            "raw": rx,
        }

    def boot_jump_to_app(self, motor_id: int, timeout_s: float = 0.2) -> bool:
        """Exit bootloader back into App (Boot cmd=5, addr=0)."""
        tx, expected_rx = self.build_boot_tx(motor_id, len_code=0, cmd=5, sector=0, address=0, payload=b"\xAA" * 8)
        rx = self._send_recv(tx, expected_rx, timeout_s=timeout_s)
        return len(rx) == expected_rx

    def restart_motor(self, motor_id: int, timeout_s: float = 3.0) -> bool:
        """Soft-reboot motor (wire_mode=7) and wait until it comes back online in App."""
        tx = self.build_app_tx(motor_id, wire_mode=7)
        self._send_recv(tx, expected_rx=APP_RX_LEN, timeout_s=0.05)
        t0 = time.monotonic()
        time.sleep(0.15)
        while time.monotonic() - t0 < timeout_s:
            fb = self.query_status(motor_id, timeout_s=0.05)
            if fb is not None:
                return True
            time.sleep(0.05)
        return False

    def change_id(self, old_id: int, new_id: int) -> None:
        """
        Execute the exact 6-step Change_ID_Safe sequence (FUN_231a26a80):
          1. Broadcast Stop (wire_mode=0, id=15) + 1 ms delay
          2. Reset old_id to Bootloader (wire_mode=7) + 80 ms delay
          3. Unlock BootFlash part 1: Boot Read 16B key from sec=0, addr=0x0020
          4. Unlock BootFlash part 2: Boot Write 16B key to sec=0, addr=0x0010
          5. Write new_id to RAM: Boot Write [new_id, 0..0] to sec=0, addr=0x0004 (target old_id)
          6. Save ID to Flash: Boot cmd=2 to sec=0, addr=0x0000 (target new_id, 3 s timeout)
        """
        if not (0 <= old_id <= MAX_MOTOR_ID and 0 <= new_id <= MAX_MOTOR_ID):
            raise ValueError(f"IDs must be in range 0..{MAX_MOTOR_ID}")

        print(f"[1/6] Broadcast Stop (ID={BROADCAST_ID})...")
        self._send_recv(self.build_app_tx(BROADCAST_ID, wire_mode=0), expected_rx=0)
        time.sleep(0.001)

        print(f"[2/6] Reboot motor ID={old_id} into Bootloader (wire_mode=7)...")
        self._send_recv(self.build_app_tx(old_id, wire_mode=7), expected_rx=APP_RX_LEN, timeout_s=0.05)
        time.sleep(0.08)

        print("[3/6] Unlock BootFlash (1/2): Read 16-byte key from addr 0x0020...")
        res_key = self.boot_cmd(old_id, len_code=8, cmd=0, sector=0, address=0x0020, payload=b"\xAA" * 16, timeout_s=0.1)
        unlock_key = res_key["payload"]
        if self.verbose:
            print(f"      Key: {hex_dump(unlock_key)}")

        print("[4/6] Unlock BootFlash (2/2): Write 16-byte key to addr 0x0010...")
        self.boot_cmd(old_id, len_code=8, cmd=1, sector=0, address=0x0010, payload=unlock_key, timeout_s=0.1)

        print(f"[5/6] Write new ID={new_id} to RAM (addr 0x0004, target old_id={old_id})...")
        res_wr = self.boot_cmd(
            old_id,
            len_code=0,
            cmd=1,
            sector=0,
            address=0x0004,
            payload=bytes([new_id]) + bytes(7),
            timeout_s=0.1,
        )
        if res_wr["payload"][0] != new_id:
            raise RuntimeError(f"Unexpected echoed ID: expected {new_id}, got {res_wr['payload'][0]}")

        print(f"[6/6] Commit ID={new_id} to Flash (cmd=2, addr 0x0000, target new_id={new_id})...")
        ts = int(time.time()) & 0xFFFFFFFF
        save_payload = self.host_tag + struct.pack("<I", ts)
        self.boot_cmd(new_id, len_code=0, cmd=2, sector=0, address=0x0000, payload=save_payload, timeout_s=3.0)

        ver = None
        for _ in range(10):
            time.sleep(0.1)
            ver = self.ask_version(new_id, timeout_s=0.05)
            if ver is not None:
                break
        if ver is None:
            print(f"      Motor still in Bootloader, sending Jump-to-App (cmd=5) to ID={new_id}...")
            self.boot_jump_to_app(new_id, timeout_s=0.2)
            for _ in range(10):
                time.sleep(0.1)
                ver = self.ask_version(new_id, timeout_s=0.05)
                if ver is not None:
                    break

        if ver is not None:
            print(f"SUCCESS: Motor ID changed {old_id} -> {new_id} (App {ver['app_str']}, Boot {ver['boot_str']})")
        else:
            print(f"SUCCESS (flash committed): Motor ID changed {old_id} -> {new_id} (power-cycle if App did not auto-start)")

    def out_pos_rotor_cal(
        self,
        motor_id: int,
        now_pos_rad: float,
        stroke_rad: float,
        same_dir: bool = True,
        ex_gear: bool = False,
    ) -> dict:
        """
        Execute OutPosRotorCal (FUN_231a1d4a0):
          - stroke_rad != 0 : Enable High-Precision Power-On Position Mode
          - stroke_rad == 0 : Disable High-Precision Mode (Factory Mode)

        Note: For IM6014 (ex_gear=False), both now_pos_rad and stroke_rad MUST be
        in [-2*pi, +2*pi] (+/- 360 deg).
        """
        if not (0 <= motor_id <= MAX_MOTOR_ID):
            raise ValueError(f"motor_id must be in range 0..{MAX_MOTOR_ID}")

        a_rad = now_pos_rad if same_dir else -now_pos_rad
        x_rad = stroke_rad if same_dir else -stroke_rad

        limit = 2.01 * math.pi  # 6.314601233715483 in UnitreeMotorSDK.dll
        if abs(a_rad) > limit:
            raise ValueError(f"A position ({a_rad:.4f} rad) must be in [-2pi, +2pi] (+/-360 deg)")
        if abs(x_rad) > limit:
            raise ValueError(f"Stroke X ({x_rad:.4f} rad) must be in [-2pi, +2pi] (+/-360 deg)")

        ver = self.ask_version(motor_id, timeout_s=0.1)
        if ver is None:
            raise RuntimeError(f"Ask_Version failed for motor ID={motor_id}")
        if ver["app_major"] < 2 or (ver["app_major"] == 2 and ver["app_minor"] < 0x0A):
            raise RuntimeError(f"App version {ver['app_str']} < 02.0A; OutPosRotorCal not supported")

        a_q15 = clamp_i16(a_rad * POS_SCALE_ROTOR)
        x_q15 = clamp_i16(x_rad * POS_SCALE_ROTOR)

        cmd_code = -1023 if ex_gear else -1024  # 0xFC01 or 0xFC00
        host_tag_u16 = struct.unpack_from("<H", self.host_tag, 0)[0]
        q_word = struct.unpack("<i", struct.pack("<HH", a_q15 & 0xFFFF, host_tag_u16))[0]

        def _send_once() -> dict:
            ts = int(time.time()) & 0xFFFFFFFF
            tx = self.build_app_tx(
                motor_id=motor_id,
                wire_mode=6,
                timeout_flag=0,
                tau=cmd_code,
                dq=x_q15,
                q=q_word,
                kp=ts & 0xFFFF,
                kd=(ts >> 16) & 0xFFFF,
            )
            rx = self._send_recv(tx, APP_RX_LEN, timeout_s=3.0)
            if not rx:
                raise TimeoutError(f"No response from motor ID={motor_id} to OutPosRotorCal")
            parsed = self.parse_app_rx(rx)
            if parsed["id"] != motor_id:
                raise RuntimeError(f"RX ID mismatch: got {parsed['id']}, expected {motor_id}")
            if parsed["wire_mode"] != 6 or parsed["tau_raw"] != cmd_code:
                raise RuntimeError(
                    f"Motor rejected/unsupported OutPosRotorCal (wire_mode={parsed['wire_mode']}, echo_cmd={parsed['tau_raw']})"
                )
            return parsed

        fb = _send_once()
        if fb["error_code"] == 1:
            # IM6014 firmware only allows one OutPosRotorCal flash write per boot;
            # soft-rebooting clears the lock cleanly.
            if self.verbose:
                print("  Motor returned run_status=1 (already calibrated this boot); soft-rebooting and retrying...")
            if not self.restart_motor(motor_id, timeout_s=3.0):
                raise RuntimeError(f"OutPosRotorCal returned run_status=1 and motor ID={motor_id} failed to reboot")
            fb = _send_once()

        if fb["error_code"] != 0:
            raise RuntimeError(f"OutPosRotorCal failed on motor: run_status={fb['error_code']}")

        cal_mode = fb["dq_raw"] & 0x03
        expected_mode = 0 if x_q15 == 0 else 2
        if cal_mode != expected_mode:
            raise RuntimeError(f"Unexpected returned cal mode: expected {expected_mode}, got {cal_mode}")

        pos_out = fb["pos_out_rad"]
        mid = a_rad + 0.5 * x_rad
        range_min = mid - math.pi
        range_max = mid + math.pi

        return {
            "enabled": expected_mode == 2,
            "cal_mode": cal_mode,
            "pos_out_rad": pos_out,
            "pos_out_deg": math.degrees(pos_out),
            "range_rad": (range_min, range_max),
            "range_deg": (math.degrees(range_min), math.degrees(range_max)),
            "version": ver,
        }


def main():
    parser = argparse.ArgumentParser(description="Unitree IM6014 Serial Configuration Tool")
    parser.add_argument("-p", "--port", default=DEFAULT_PORT, help=f"Serial port (default: {DEFAULT_PORT})")
    parser.add_argument("-b", "--baud", type=int, default=DEFAULT_BAUD, help=f"Baud rate (default: {DEFAULT_BAUD})")
    parser.add_argument("-v", "--verbose", action="store_true", help="Print TX/RX hex packets")

    sub = parser.add_subparsers(dest="cmd", required=True)

    sub.add_parser("scan", help="Scan motor IDs 0..14 (read-only)")

    p_ver = sub.add_parser("version", help="Query motor Boot/App version")
    p_ver.add_argument("id", type=int, help="Motor ID (0..14)")

    p_cid = sub.add_parser("change-id", help="Persistently change motor ID")
    p_cid.add_argument("old_id", type=int, help="Current motor ID (0..14)")
    p_cid.add_argument("new_id", type=int, help="Target motor ID (0..14)")

    p_hp = sub.add_parser("high-precision", help="Set high-precision power-on position / zero point")
    p_hp.add_argument("id", type=int, help="Motor ID (0..14)")
    p_hp.add_argument("--pos-a", default="0", help="Desired position at current limit A (default: 0)")
    p_hp.add_argument("--stroke", default="360", help="Stroke X from A to B (default: 360 deg = 2pi; range +/-360 deg / +/-2pi)")
    p_hp.add_argument("--unit", choices=["deg", "rad"], default="deg", help="Input angle unit (default: deg; 'pi' suffix always means radians)")
    p_hp.add_argument("--reverse-dir", action="store_true", help="Negate A and X (same_dir=0)")

    p_fac = sub.add_parser("factory-mode", help="Restore default factory power-on position mode")
    p_fac.add_argument("id", type=int, help="Motor ID (0..14)")

    p_rst = sub.add_parser("reset", help="Soft-reboot motor (wire_mode=7)")
    p_rst.add_argument("id", type=int, help="Motor ID (0..14)")

    args = parser.parse_args()

    with IM6014Client(args.port, args.baud, verbose=args.verbose) as client:
        if args.cmd == "scan":
            found = []
            print(f"Scanning {args.port} @ {args.baud} bps (IDs 0..{MAX_MOTOR_ID})...")
            for mid in range(MAX_MOTOR_ID + 1):
                fb = client.query_status(mid, timeout_s=0.03)
                if fb is not None:
                    ver = client.ask_version(mid, timeout_s=0.05)
                    ver_str = f"Boot={ver['boot_str']} App={ver['app_str']}" if ver else "Ver=N/A"
                    print(
                        f"  [FOUND] ID={mid:2d} | {ver_str} | "
                        f"pos_out={fb['pos_out_rad']:+.4f} rad ({math.degrees(fb['pos_out_rad']):+.2f} deg) | "
                        f"T_drv={fb['temp_driver']}C T_wnd={fb['temp_winding']}C | "
                        f"err=0x{fb['error_code']:08X} warn=0x{fb['warning_code']:02X}"
                    )
                    found.append(mid)
            if not found:
                print("  No motors responded.")

        elif args.cmd == "version":
            ver = client.ask_version(args.id, timeout_s=0.1)
            if ver is None:
                print(f"No response from ID={args.id}", file=sys.stderr)
                sys.exit(1)
            print(f"ID={ver['id']} Boot={ver['boot_str']} App={ver['app_str']}")

        elif args.cmd == "change-id":
            client.change_id(args.old_id, args.new_id)

        elif args.cmd == "high-precision":
            a_rad = parse_angle(args.pos_a, args.unit)
            x_rad = parse_angle(args.stroke, args.unit)
            if x_rad == 0.0:
                print("Warning: stroke=0 restores factory mode; use 'factory-mode' if intended.")
            res = client.out_pos_rotor_cal(
                args.id,
                now_pos_rad=a_rad,
                stroke_rad=x_rad,
                same_dir=not args.reverse_dir,
            )
            rmin, rmax = res["range_rad"]
            dmin, dmax = res["range_deg"]
            print(
                f"SUCCESS (ID={args.id}, App {res['version']['app_str']}): High-Precision Mode ENABLED\n"
                f"  Reported output position : {res['pos_out_rad']:+.4f} rad ({res['pos_out_deg']:+.2f} deg)\n"
                f"  Valid power-on range     : [{rmin:+.4f}, {rmax:+.4f}] rad ([{dmin:+.2f}, {dmax:+.2f}] deg)"
            )

        elif args.cmd == "factory-mode":
            res = client.out_pos_rotor_cal(args.id, now_pos_rad=0.0, stroke_rad=0.0)
            print(
                f"SUCCESS (ID={args.id}, App {res['version']['app_str']}): Factory Mode RESTORED\n"
                f"  Reported output position : {res['pos_out_rad']:+.4f} rad ({res['pos_out_deg']:+.2f} deg)"
            )

        elif args.cmd == "reset":
            ok = client.restart_motor(args.id)
            if not ok:
                print(f"Motor ID={args.id} did not reply after reset", file=sys.stderr)
                sys.exit(1)
            print(f"SUCCESS: Motor ID={args.id} rebooted and back online")


if __name__ == "__main__":
    main()
