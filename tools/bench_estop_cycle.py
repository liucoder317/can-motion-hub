#!/usr/bin/env python3
"""Run repeated enable -> estop -> clear_estop -> reset cycles over G0B1 USART1 CLI.

Zero third-party dependencies on Windows (uses Win32 serial API via ctypes).
Strictly preserves physical reset gating; every rejected reset is counted and logged.
"""

from __future__ import annotations

import argparse
import ctypes
from ctypes import wintypes
from datetime import datetime
from pathlib import Path
import re
import sys
import time


# Win32 serial constants
GENERIC_READ = 0x80000000
GENERIC_WRITE = 0x40000000
OPEN_EXISTING = 3
INVALID_HANDLE_VALUE = wintypes.HANDLE(-1).value
PURGE_RXCLEAR = 0x0008
PURGE_TXCLEAR = 0x0004
NOPARITY = 0
ONESTOPBIT = 0


class DCB(ctypes.Structure):
    _fields_ = [
        ("DCBlength", wintypes.DWORD),
        ("BaudRate", wintypes.DWORD),
        ("fBitFields", wintypes.DWORD),
        ("wReserved", wintypes.WORD),
        ("XonLim", wintypes.WORD),
        ("XoffLim", wintypes.WORD),
        ("ByteSize", wintypes.BYTE),
        ("Parity", wintypes.BYTE),
        ("StopBits", wintypes.BYTE),
        ("XonChar", ctypes.c_char),
        ("XoffChar", ctypes.c_char),
        ("ErrorChar", ctypes.c_char),
        ("EofChar", ctypes.c_char),
        ("EvtChar", ctypes.c_char),
        ("wReserved1", wintypes.WORD),
    ]


class COMMTIMEOUTS(ctypes.Structure):
    _fields_ = [
        ("ReadIntervalTimeout", wintypes.DWORD),
        ("ReadTotalTimeoutMultiplier", wintypes.DWORD),
        ("ReadTotalTimeoutConstant", wintypes.DWORD),
        ("WriteTotalTimeoutMultiplier", wintypes.DWORD),
        ("WriteTotalTimeoutConstant", wintypes.DWORD),
    ]


class WinSerialPort:
    """Minimal blocking/timeout line-oriented serial port on Windows."""

    def __init__(self, port: str, baud: int = 115200) -> None:
        self.port = port
        self.baud = baud
        self._handle: int | None = None
        self._buf = bytearray()
        self._k32 = ctypes.WinDLL("kernel32", use_last_error=True)
        self._setup_prototypes()

    def _setup_prototypes(self) -> None:
        k = self._k32
        k.CreateFileW.argtypes = [
            wintypes.LPCWSTR,
            wintypes.DWORD,
            wintypes.DWORD,
            wintypes.LPVOID,
            wintypes.DWORD,
            wintypes.DWORD,
            wintypes.HANDLE,
        ]
        k.CreateFileW.restype = wintypes.HANDLE
        k.CloseHandle.argtypes = [wintypes.HANDLE]
        k.CloseHandle.restype = wintypes.BOOL
        k.GetCommState.argtypes = [wintypes.HANDLE, ctypes.POINTER(DCB)]
        k.GetCommState.restype = wintypes.BOOL
        k.SetCommState.argtypes = [wintypes.HANDLE, ctypes.POINTER(DCB)]
        k.SetCommState.restype = wintypes.BOOL
        k.SetCommTimeouts.argtypes = [wintypes.HANDLE, ctypes.POINTER(COMMTIMEOUTS)]
        k.SetCommTimeouts.restype = wintypes.BOOL
        k.PurgeComm.argtypes = [wintypes.HANDLE, wintypes.DWORD]
        k.PurgeComm.restype = wintypes.BOOL
        k.WriteFile.argtypes = [
            wintypes.HANDLE,
            wintypes.LPCVOID,
            wintypes.DWORD,
            ctypes.POINTER(wintypes.DWORD),
            wintypes.LPVOID,
        ]
        k.WriteFile.restype = wintypes.BOOL
        k.ReadFile.argtypes = [
            wintypes.HANDLE,
            wintypes.LPVOID,
            wintypes.DWORD,
            ctypes.POINTER(wintypes.DWORD),
            wintypes.LPVOID,
        ]
        k.ReadFile.restype = wintypes.BOOL

    def open(self) -> None:
        dev = self.port if self.port.startswith("\\\\.\\") else f"\\\\.\\{self.port}"
        h = self._k32.CreateFileW(
            dev, GENERIC_READ | GENERIC_WRITE, 0, None, OPEN_EXISTING, 0, None
        )
        if h == INVALID_HANDLE_VALUE:
            err = ctypes.get_last_error()
            raise OSError(f"Failed to open {self.port} (WinError {err}). Close VOFA+ / serial monitors first.")
        self._handle = h

        dcb = DCB()
        dcb.DCBlength = ctypes.sizeof(DCB)
        if not self._k32.GetCommState(h, ctypes.byref(dcb)):
            self.close()
            raise OSError(f"GetCommState failed (WinError {ctypes.get_last_error()})")
        dcb.BaudRate = self.baud
        dcb.ByteSize = 8
        dcb.Parity = NOPARITY
        dcb.StopBits = ONESTOPBIT
        dcb.fBitFields = 0x0001  # fBinary=1, disable flow control
        if not self._k32.SetCommState(h, ctypes.byref(dcb)):
            self.close()
            raise OSError(f"SetCommState failed (WinError {ctypes.get_last_error()})")

        timeouts = COMMTIMEOUTS(
            ReadIntervalTimeout=20,
            ReadTotalTimeoutMultiplier=0,
            ReadTotalTimeoutConstant=50,
            WriteTotalTimeoutMultiplier=0,
            WriteTotalTimeoutConstant=500,
        )
        if not self._k32.SetCommTimeouts(h, ctypes.byref(timeouts)):
            self.close()
            raise OSError(f"SetCommTimeouts failed (WinError {ctypes.get_last_error()})")
        self._k32.PurgeComm(h, PURGE_RXCLEAR | PURGE_TXCLEAR)

    def close(self) -> None:
        if self._handle is not None:
            self._k32.CloseHandle(self._handle)
            self._handle = None

    def flush_rx(self) -> None:
        self._buf.clear()
        if self._handle is not None:
            self._k32.PurgeComm(self._handle, PURGE_RXCLEAR)

    def write_line(self, line: str) -> None:
        if self._handle is None:
            raise RuntimeError("Serial port is not open")
        payload = (line + "\r\n").encode("ascii")
        written = wintypes.DWORD(0)
        ok = self._k32.WriteFile(
            self._handle, payload, len(payload), ctypes.byref(written), None
        )
        if not ok or written.value != len(payload):
            raise OSError(f"WriteFile failed (WinError {ctypes.get_last_error()})")

    def read_line(self, timeout_s: float) -> str | None:
        if self._handle is None:
            raise RuntimeError("Serial port is not open")
        deadline = time.monotonic() + timeout_s
        chunk = ctypes.create_string_buffer(256)
        nread = wintypes.DWORD(0)
        while True:
            idx = self._buf.find(b"\n")
            if idx >= 0:
                raw = bytes(self._buf[: idx + 1])
                del self._buf[: idx + 1]
                return raw.decode("ascii", errors="replace").strip()
            if time.monotonic() >= deadline:
                return None
            ok = self._k32.ReadFile(self._handle, chunk, 256, ctypes.byref(nread), None)
            if not ok:
                raise OSError(f"ReadFile failed (WinError {ctypes.get_last_error()})")
            if nread.value > 0:
                self._buf.extend(chunk.raw[: nread.value])


class DryRunPort:
    """Offline simulator for self-testing the cycle runner without hardware."""

    def __init__(self, dual: bool = False, fail_reset_once_at: int = 3) -> None:
        self._queue: list[str] = []
        self._dual = dual
        self._state = 1
        self._stepper_state = 1
        self._latch = 0
        self._estop_req = 0
        self._reset_attempts = 0
        self._reset1_ok = False
        self._fail_reset_once_at = fail_reset_once_at

    def open(self) -> None:
        pass

    def close(self) -> None:
        pass

    def flush_rx(self) -> None:
        self._queue.clear()

    def write_line(self, line: str) -> None:
        if line == "status":
            phase = 5 if self._state == 3 else 0
            self._queue.extend(
                [
                    f"state={self._state} phase={phase} online=1 pos=0 target=0 fault=0 node=0 aux=0 at=0 alert=0 warn=0/0 echo=0",
                    f"latch={self._latch} gen=1 offline=0 bo=0/0 TEC=0 REC=0 LEC=0 RF0L=0 drop=0 gap=0 throttle=0",
                    f"estop=req/enq/tx/timeout {self._estop_req}/{self._estop_req}/{self._estop_req}/0 jitter_ms=0 overrun=0 uart_drop=0 result=0",
                    f"stepper online={1 if self._dual else 0} state={self._stepper_state} homed={1 if self._dual else 0} pos_001mm=1000",
                    "stack_peak_pct safety=25 control=36 cli=41",
                ]
            )
        elif line == "enable 1":
            self._state = 3
            self._queue.extend(["queued", "accepted"])
        elif line == "enable 2":
            self._stepper_state = 3
            self._queue.extend(["queued", "accepted"])
        elif line == "disable":
            self._state = 1
            self._stepper_state = 1
            self._queue.extend(["queued", "accepted"])
        elif line == "estop":
            self._state = 5
            self._stepper_state = 5
            self._latch = 1
            self._reset1_ok = False
            self._estop_req += 1
            self._queue.append("estop requested")
        elif line == "clear_estop":
            self._queue.extend(["queued", "accepted"])
        elif line == "reset 1":
            self._reset_attempts += 1
            if not self._dual:
                if self._reset_attempts == self._fail_reset_once_at:
                    self._queue.extend(["queued", "rejected"])
                else:
                    self._state = 1
                    self._latch = 0
                    self._queue.extend(["queued", "reset confirmed, idle"])
            else:
                self._reset1_ok = True
                self._queue.append("queued")
        elif line == "reset 2":
            if self._dual and self._reset1_ok:
                if self._reset_attempts == self._fail_reset_once_at:
                    self._reset_attempts += 1
                    self._queue.extend(["queued", "rejected"])
                else:
                    self._state = 1
                    self._stepper_state = 1
                    self._latch = 0
                    self._reset1_ok = False
                    self._queue.extend(["queued", "reset confirmed, idle"])
            else:
                self._queue.extend(["queued", "rejected"])
        else:
            self._queue.append("invalid command or range")

    def read_line(self, timeout_s: float) -> str | None:
        _ = timeout_s
        if self._queue:
            return self._queue.pop(0)
        return None


def parse_kv_pairs(lines: list[str]) -> dict[str, str]:
    kv: dict[str, str] = {}
    for line in lines:
        is_stepper = line.lstrip().startswith("stepper ")
        for k, v in re.findall(r"([A-Za-z0-9_]+)=([^\s]+)", line):
            key = f"stepper_{k}" if is_stepper else k
            kv[key] = v
    return kv


def read_status(port, log_fn, timeout_s: float = 1.5) -> tuple[list[str], dict[str, str]]:
    port.write_line("status")
    lines: list[str] = []
    deadline = time.monotonic() + timeout_s
    while len(lines) < 6 and time.monotonic() < deadline:
        ln = port.read_line(max(0.05, deadline - time.monotonic()))
        if ln is None:
            break
        if ln:
            lines.append(ln)
            log_fn(f"RX: {ln}")
            if ln.startswith("stack_peak_pct"):
                break
    return lines, parse_kv_pairs(lines)


def drain_lines(port, log_fn, duration_s: float) -> list[str]:
    seen: list[str] = []
    deadline = time.monotonic() + duration_s
    while time.monotonic() < deadline:
        ln = port.read_line(min(0.04, max(0.01, deadline - time.monotonic())))
        if ln:
            seen.append(ln)
            log_fn(f"RX: {ln}")
    return seen


def send_and_wait(port, cmd: str, expect_tokens: tuple[str, ...], log_fn, timeout_s: float = 2.0) -> tuple[str | None, list[str]]:
    log_fn(f"TX: {cmd}")
    port.write_line(cmd)
    seen: list[str] = []
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        ln = port.read_line(max(0.05, deadline - time.monotonic()))
        if ln is None:
            continue
        if not ln:
            continue
        seen.append(ln)
        log_fn(f"RX: {ln}")
        for tok in expect_tokens:
            if tok in ln:
                return tok, seen
    return None, seen


def perform_reset(port, dual: bool, log_fn, timeout_s: float = 2.0) -> str | None:
    if not dual:
        tok, _ = send_and_wait(
            port,
            "reset 1",
            ("reset confirmed, idle", "rejected", "reset refused", "timeout", "tx failed"),
            log_fn,
            timeout_s=timeout_s,
        )
        return tok

    tok1, _ = send_and_wait(
        port,
        "reset 1",
        ("queued", "reset confirmed, idle", "rejected", "reset refused", "timeout", "tx failed"),
        log_fn,
        timeout_s=timeout_s,
    )
    if tok1 != "queued":
        return tok1
    extra = drain_lines(port, log_fn, 0.14)
    for ln in extra:
        for err_tok in ("rejected", "reset refused", "timeout", "tx failed"):
            if err_tok in ln:
                return err_tok
        if "reset confirmed, idle" in ln:
            return "reset confirmed, idle"

    tok2, _ = send_and_wait(
        port,
        "reset 2",
        ("reset confirmed, idle", "rejected", "reset refused", "timeout", "tx failed"),
        log_fn,
        timeout_s=timeout_s,
    )
    return tok2


def run_cycles(args: argparse.Namespace) -> int:
    log_lines: list[str] = []

    def log(msg: str) -> None:
        ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        entry = f"[{ts}] {msg}"
        log_lines.append(entry)
        print(entry, flush=True)

    port = DryRunPort(dual=args.dual) if args.dry_run else WinSerialPort(args.port, args.baud)
    port.open()
    try:
        time.sleep(0.1)
        port.flush_rx()

        mode_str = "dual-axis" if args.dual else "single-axis"
        log(
            f"=== Start estop cycle test ({mode_str}): port={args.port}, rounds={args.rounds}, "
            f"hold_ms={args.hold_ms}, settle_ms={args.settle_ms} ==="
        )
        _, st_start = read_status(port, log)
        if not st_start:
            log("ERROR: no response to initial 'status'. Check COM port, baud rate (115200), and G0B1 power.")
            return 2

        if st_start.get("online") != "1":
            log(f"ERROR: node 1 not online (online={st_start.get('online')}). Abort before starting cycles.")
            return 2

        if args.dual:
            if st_start.get("stepper_online") != "1":
                log(f"ERROR: node 2 not online (stepper_online={st_start.get('stepper_online')}). Abort.")
                return 2
            if st_start.get("stepper_homed") != "1":
                log("ERROR: node 2 is not homed (homed=0). Run 'home 2' after verifying travel clearance first.")
                return 2

        if st_start.get("state") == "3" or (args.dual and st_start.get("stepper_state") == "3"):
            if not args.pre_clear:
                log("ERROR: axis is currently OP_ENABLED (state=3). Disable manually or pass --pre-clear.")
                return 2
            log("Pre-disabling active OP_ENABLED state (--pre-clear)...")
            send_and_wait(port, "disable", ("accepted", "rejected", "timeout"), log)
            time.sleep(0.15)
            _, st_start = read_status(port, log)

        if st_start.get("latch") == "1":
            if not args.pre_clear:
                log("ERROR: master is currently latched (latch=1). Clear manually or pass --pre-clear.")
                return 2
            log("Pre-clearing existing latch (--pre-clear)...")
            send_and_wait(port, "clear_estop", ("accepted", "rejected", "timeout"), log)
            time.sleep(0.15)
            tok = perform_reset(port, args.dual, log)
            if tok != "reset confirmed, idle":
                log(f"ERROR: pre-clear reset failed ({tok}).")
                return 2

        valid_rounds = 0
        failed_rounds = 0
        reset_rejected_cnt = 0
        reset_refused_cnt = 0

        for idx in range(1, args.rounds + 1):
            log(f"--- Round {idx}/{args.rounds} ---")
            tok, _ = send_and_wait(
                port,
                "enable 1",
                ("accepted", "rejected", "timeout", "tx failed"),
                log,
                timeout_s=2.0,
            )
            if tok != "accepted":
                log(f"WARN: round {idx} enable 1 failed ({tok})")
                failed_rounds += 1
                break

            # Wait up to 600 ms for node 1 seeding + enable handshake to finish before enabling node 2
            reached_n1 = False
            en1_deadline = time.monotonic() + 0.6
            last_state = "?"
            last_phase = "?"
            while time.monotonic() < en1_deadline:
                time.sleep(0.06)
                _, st_en1 = read_status(port, log)
                last_state = st_en1.get("state", "?")
                last_phase = st_en1.get("phase", "?")
                if last_state == "3" and last_phase == "5":
                    reached_n1 = True
                    break
                if st_en1.get("latch") == "1" or last_state == "5":
                    break
            if not reached_n1:
                log(
                    f"WARN: round {idx} node 1 did not reach OP_ENABLED "
                    f"(state={last_state}, phase={last_phase})"
                )
                failed_rounds += 1
                break

            if args.dual:
                tok2, _ = send_and_wait(
                    port,
                    "enable 2",
                    ("accepted", "rejected", "timeout", "tx failed"),
                    log,
                    timeout_s=2.0,
                )
                if tok2 != "accepted":
                    log(f"WARN: round {idx} enable 2 failed ({tok2})")
                    failed_rounds += 1
                    break

                reached_n2 = False
                en2_deadline = time.monotonic() + 0.6
                last_stepper = "?"
                while time.monotonic() < en2_deadline:
                    time.sleep(0.06)
                    _, st_en2 = read_status(port, log)
                    last_stepper = st_en2.get("stepper_state", "?")
                    if last_stepper == "3":
                        reached_n2 = True
                        break
                    if st_en2.get("latch") == "1" or st_en2.get("state") == "5" or last_stepper == "5":
                        break
                if not reached_n2:
                    log(f"WARN: round {idx} node 2 did not reach OP_ENABLED (stepper_state={last_stepper})")
                    failed_rounds += 1
                    break

            time.sleep(args.hold_ms / 1000.0)

            tok, _ = send_and_wait(port, "estop", ("estop requested",), log, timeout_s=1.0)
            if tok != "estop requested":
                log(f"WARN: round {idx} estop no ack ({tok})")
                failed_rounds += 1
                break

            time.sleep(args.settle_ms / 1000.0)

            tok, _ = send_and_wait(
                port,
                "clear_estop",
                ("accepted", "rejected", "timeout", "tx failed"),
                log,
                timeout_s=2.0,
            )
            if tok != "accepted":
                log(f"WARN: round {idx} clear_estop failed ({tok})")
                failed_rounds += 1
                break

            time.sleep(0.12)

            reset_ok = False
            for attempt in range(1, args.reset_retry + 2):
                tok = perform_reset(port, args.dual, log, timeout_s=2.0)
                if tok == "reset confirmed, idle":
                    reset_ok = True
                    break
                if tok == "rejected":
                    reset_rejected_cnt += 1
                elif tok == "reset refused":
                    reset_refused_cnt += 1
                log(f"NOTE: round {idx} reset attempt {attempt} got '{tok}', waiting {args.retry_wait_ms} ms")
                time.sleep(args.retry_wait_ms / 1000.0)

            if not reset_ok:
                log(f"ERROR: round {idx} reset failed after retries. Stopping safely.")
                failed_rounds += 1
                break

            valid_rounds += 1
            if idx % 10 == 0 or idx == args.rounds:
                read_status(port, log)
            time.sleep(args.gap_ms / 1000.0)

        log("=== Final Status ===")
        _, st_end = read_status(port, log)

        log("=== Summary ===")
        log(f"Mode               : {mode_str}")
        log(f"Target rounds      : {args.rounds}")
        log(f"Valid rounds       : {valid_rounds}")
        log(f"Failed rounds      : {failed_rounds}")
        log(f"Reset rejected     : {reset_rejected_cnt}")
        log(f"Reset refused      : {reset_refused_cnt}")
        log(
            "Counters (end)     : "
            f"TEC={st_end.get('TEC')} REC={st_end.get('REC')} LEC={st_end.get('LEC')} "
            f"RF0L={st_end.get('RF0L')} drop={st_end.get('drop')} gap={st_end.get('gap')} "
            f"jitter_ms={st_end.get('jitter_ms')} overrun={st_end.get('overrun')} "
            f"uart_drop={st_end.get('uart_drop')}"
        )
        log(
            "Stack peak % (end) : "
            f"safety={st_end.get('safety')} control={st_end.get('control')} cli={st_end.get('cli')}"
        )

        if args.log:
            out_path = Path(args.log)
            out_path.parent.mkdir(parents=True, exist_ok=True)
            out_path.write_text("\n".join(log_lines) + "\n", encoding="utf-8")
            print(f"Saved log to {out_path}")

        return 0 if (valid_rounds == args.rounds and failed_rounds == 0) else 1
    finally:
        port.close()


def main() -> int:
    ap = argparse.ArgumentParser(
        description="Run repeated enable -> estop -> clear_estop -> reset cycles on G0B1 CLI."
    )
    ap.add_argument("--port", default="COM9", help="Serial port name (default: COM9)")
    ap.add_argument("--baud", type=int, default=115200, help="Baud rate (default: 115200)")
    ap.add_argument("--rounds", type=int, default=30, help="Number of estop cycles (default: 30)")
    ap.add_argument("--dual", action="store_true", help="Enable and reset both node 1 (G431) and node 2 (F405)")
    ap.add_argument("--hold-ms", type=int, default=250, help="Hold time in OP_ENABLED before estop (ms)")
    ap.add_argument("--settle-ms", type=int, default=250, help="Wait time after estop before clear_estop (ms)")
    ap.add_argument("--gap-ms", type=int, default=150, help="Idle gap between rounds (ms)")
    ap.add_argument("--reset-retry", type=int, default=3, help="Extra reset retries if physically not settled yet")
    ap.add_argument("--retry-wait-ms", type=int, default=200, help="Delay between reset retries (ms)")
    ap.add_argument("--pre-clear", action="store_true", help="Clear existing latch before round 1")
    ap.add_argument("--log", default="", help="Optional output log file path")
    ap.add_argument("--dry-run", action="store_true", help="Run offline with built-in simulator")
    return run_cycles(ap.parse_args())


if __name__ == "__main__":
    sys.exit(main())
