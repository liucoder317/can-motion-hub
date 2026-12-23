#!/usr/bin/env python3
"""Analyze Saleae Logic 2 CSV exports for CAN estop disable latency and fast-loop PB9 width.

Supports two ways to locate CAN 0x000 (cmd=0x01) SOF timestamps:
  1) Preferred: pass Logic 2 CAN Analyzer export via --can <can.csv> together with
     digital transition export via --digital <digital.csv>.
  2) Fallback: pass only --digital <digital.csv>; a built-in 500 kbps Classic CAN
     decoder extracts 0x000 (cmd=0x01) SOF timestamps directly from CH0.

Zero third-party dependencies (standard library only).
"""

from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path
import re
import statistics
import sys


def percentile_exact_rank(sorted_vals: list[float], q: float) -> float:
    """Nearest-rank order statistic: r_q = ceil(q * N), 1-indexed."""
    if not sorted_vals:
        return math.nan
    n = len(sorted_vals)
    rank = max(1, min(n, math.ceil(q * n)))
    return sorted_vals[rank - 1]


def find_column(headers: list[str], candidates: list[str], fallback_idx: int | None = None) -> str:
    norm = {h.strip().lower(): h for h in headers}
    for cand in candidates:
        c = cand.strip().lower()
        if c in norm:
            return norm[c]
    for h in headers:
        hl = h.strip().lower()
        for cand in candidates:
            if cand.strip().lower() in hl:
                return h
    if fallback_idx is not None and 0 <= fallback_idx < len(headers):
        return headers[fallback_idx]
    raise ValueError(f"Column not found among {headers!r}; tried {candidates!r}")


def load_digital_transitions(
    csv_path: Path,
    ch_can: str | None,
    ch_fault: str | None,
    ch_dbg: str | None,
    ch_f4: str | None = None,
) -> tuple[
    list[tuple[float, int]],
    list[tuple[float, int]],
    list[tuple[float, int]],
    list[tuple[float, int]],
]:
    """Load per-channel (time_s, level) change events from a Logic 2 digital CSV."""
    with csv_path.open("r", encoding="utf-8-sig", newline="") as f:
        reader = csv.DictReader(f)
        if not reader.fieldnames:
            raise ValueError(f"Empty CSV header: {csv_path}")
        headers = list(reader.fieldnames)
        t_col = find_column(headers, ["Time [s]", "Time[s]", "time"], 0)
        can_col = find_column(headers, [ch_can] if ch_can else ["Channel 0", "CH0", "CAN"], 1)
        fault_col = find_column(headers, [ch_fault] if ch_fault else ["Channel 1", "CH1", "PA15", "PC6", "FAULT"], 2)
        dbg_col = (
            find_column(headers, [ch_dbg] if ch_dbg else ["Channel 2", "CH2", "PB9", "DBG"], 3)
            if (ch_dbg is not None or len(headers) > 3)
            else None
        )
        f4_col = (
            find_column(headers, [ch_f4] if ch_f4 else ["Channel 3", "CH3", "ENN", "F405", "PB2"], 4)
            if (ch_f4 is not None or len(headers) > 4)
            else None
        )

        can_ev: list[tuple[float, int]] = []
        fault_ev: list[tuple[float, int]] = []
        dbg_ev: list[tuple[float, int]] = []
        f4_ev: list[tuple[float, int]] = []

        prev_can = prev_fault = prev_dbg = prev_f4 = None
        for row in reader:
            t = float(row[t_col])
            v_can = 1 if int(float(row[can_col])) != 0 else 0
            v_fault = 1 if int(float(row[fault_col])) != 0 else 0
            if v_can != prev_can:
                can_ev.append((t, v_can))
                prev_can = v_can
            if v_fault != prev_fault:
                fault_ev.append((t, v_fault))
                prev_fault = v_fault
            if dbg_col is not None:
                v_dbg = 1 if int(float(row[dbg_col])) != 0 else 0
                if v_dbg != prev_dbg:
                    dbg_ev.append((t, v_dbg))
                    prev_dbg = v_dbg
            if f4_col is not None:
                v_f4 = 1 if int(float(row[f4_col])) != 0 else 0
                if v_f4 != prev_f4:
                    f4_ev.append((t, v_f4))
                    prev_f4 = v_f4

    return can_ev, fault_ev, dbg_ev, f4_ev


def decode_can_estop_from_digital(
    can_ev: list[tuple[float, int]],
    bitrate: int = 500_000,
    dominant_level: int = 0,
    target_id: int = 0x000,
    target_cmd: int | None = 0x01,
) -> list[float]:
    """Decode Classic CAN 11-bit standard frames from digital edges and return matching SOF times."""
    if len(can_ev) < 2:
        return []
    bit_t = 1.0 / float(bitrate)
    t_end = can_ev[-1][0]

    # Cursor helper: sample signal level at time t (monotonically increasing t)
    idx = 0
    n = len(can_ev)

    def level_at(t: float) -> int:
        nonlocal idx
        while idx + 1 < n and can_ev[idx + 1][0] <= t:
            idx += 1
        return can_ev[idx][1]

    sofs: list[float] = []
    scan_i = 1
    min_next_t = can_ev[0][0]

    while scan_i < n:
        t_edge, lvl = can_ev[scan_i]
        scan_i += 1
        if t_edge < min_next_t:
            continue
        # SOF is recessive -> dominant edge after idle
        if lvl != dominant_level:
            continue
        prev_t, prev_lvl = can_ev[scan_i - 2]
        if prev_lvl == dominant_level:
            continue
        # Require at least 6 recessive bits (EOF/IFS) before SOF unless very start of file
        if (scan_i - 2) > 0 and (t_edge - prev_t) < 5.5 * bit_t:
            continue

        # Sample bit stream with CAN bit-destuffing starting at SOF (bit 0)
        idx = scan_i - 1
        t_sample = t_edge + 0.5 * bit_t
        raw_bits: list[int] = []
        run_val = dominant_level
        run_len = 1  # SOF counts as 1st dominant bit
        raw_bits.append(0)  # Logical 0 = dominant, 1 = recessive
        ok = True

        # Decode up to 128 unstuffed bits (11-bit ID + ctrl + 8B data + 15b CRC)
        total_bits_needed = 19  # SOF(1)+ID(11)+RTR(1)+IDE(1)+r0(1)+DLC(4)
        dlc = 0
        for _ in range(160):
            t_sample += bit_t
            if t_sample > t_end:
                ok = False
                break
            b_phys = level_at(t_sample)
            b_log = 0 if b_phys == dominant_level else 1
            if run_len == 5:
                # Stuff bit must invert previous run
                if b_phys == run_val:
                    ok = False
                    break
                run_val = b_phys
                run_len = 1
                continue
            if b_phys == run_val:
                run_len += 1
            else:
                run_val = b_phys
                run_len = 1
            raw_bits.append(b_log)

            if len(raw_bits) == 19:
                rtr = raw_bits[12]
                ide = raw_bits[13]
                dlc = (raw_bits[15] << 3) | (raw_bits[16] << 2) | (raw_bits[17] << 1) | raw_bits[18]
                if rtr != 0 or ide != 0 or dlc > 8:
                    ok = False
                    break
                total_bits_needed = 19 + dlc * 8 + 15
            elif len(raw_bits) >= total_bits_needed and len(raw_bits) >= 19:
                break

        if not ok or len(raw_bits) < total_bits_needed:
            continue

        arb_id = 0
        for b in raw_bits[1:12]:
            arb_id = (arb_id << 1) | b
        data_bytes: list[int] = []
        for bi in range(dlc):
            byte_val = 0
            base = 19 + bi * 8
            for k in range(8):
                byte_val = (byte_val << 1) | raw_bits[base + k]
            data_bytes.append(byte_val)

        if arb_id == target_id:
            if target_cmd is None or (dlc >= 1 and data_bytes[0] == target_cmd):
                sofs.append(t_edge)

        # Advance past current frame (CRC delim + ACK + EOF)
        min_next_t = t_sample + 9.0 * bit_t

    return sofs


def load_can_estop_from_analyzer_csv(
    csv_path: Path,
    target_id: int = 0x000,
    target_cmd: int | None = 0x01,
) -> list[float]:
    """Parse Logic 2 CAN Analyzer CSV (supports both legacy and Logic 2 v2 frame formats)."""
    sofs: list[float] = []
    with csv_path.open("r", encoding="utf-8-sig", newline="") as f:
        reader = csv.DictReader(f)
        if not reader.fieldnames:
            raise ValueError(f"Empty CAN CSV: {csv_path}")
        headers = list(reader.fieldnames)
        t_col = find_column(headers, ["start_time", "Time [s]", "time"], 0)
        type_col = None
        for cand in ("type", "name"):
            for h in headers:
                if h.strip().lower() == cand:
                    type_col = h
                    break
        id_col = None
        for h in headers:
            if h.strip().lower() in ("identifier", "id", "can id"):
                id_col = h
                break
        data_col = None
        for h in headers:
            if h.strip().lower() in ("data", "byte", "payload"):
                data_col = h
                break

        cur_match_sof: float | None = None
        cur_data_checked = False

        for row in reader:
            rtype = (row[type_col].strip().lower() if type_col else "")
            t = float(row[t_col])

            # Format A: Logic 2 v2 separate rows (identifier -> control -> data -> crc)
            if rtype in ("identifier", "identifier_field"):
                raw_id = (row[id_col] if id_col else "").strip()
                if raw_id:
                    val_id = int(raw_id, 0)
                    if val_id == target_id:
                        cur_match_sof = t
                        cur_data_checked = False
                        if target_cmd is None:
                            sofs.append(t)
                            cur_match_sof = None
                    else:
                        cur_match_sof = None
                continue

            if rtype in ("data", "data_field") and cur_match_sof is not None and not cur_data_checked:
                raw_d = (row[data_col] if data_col else "").strip()
                if raw_d:
                    first_byte = int(re.split(r"[\s,;]+", raw_d)[0], 0)
                    cur_data_checked = True
                    if first_byte == target_cmd:
                        sofs.append(cur_match_sof)
                    cur_match_sof = None
                continue

            # Format B: One row per CAN frame with both id and data columns
            if id_col and row[id_col].strip() and rtype not in ("control", "crc", "ack"):
                val_id = int(row[id_col].strip(), 0)
                if val_id == target_id:
                    if target_cmd is None:
                        sofs.append(t)
                    elif data_col and row[data_col].strip():
                        first_byte = int(re.split(r"[\s,;]+", row[data_col].strip())[0], 0)
                        if first_byte == target_cmd:
                            sofs.append(t)

    return sofs


def pair_estop_latencies(
    sofs: list[float],
    fault_ev: list[tuple[float, int]],
    max_window_s: float = 0.010,
    edge: str = "falling",
) -> tuple[list[tuple[float, float, float]], int, int]:
    """Pair each trigger with the first target edge ('falling' 1->0 or 'rising' 0->1) within max_window_s."""
    want_prev, want_curr = (1, 0) if edge == "falling" else (0, 1)
    edge_times = [
        fault_ev[i][0]
        for i in range(1, len(fault_ev))
        if fault_ev[i - 1][1] == want_prev and fault_ev[i][1] == want_curr
    ]

    pairs: list[tuple[float, float, float]] = []
    used_edges: set[int] = set()
    e_idx = 0
    for sof in sofs:
        while e_idx < len(edge_times) and edge_times[e_idx] < sof:
            e_idx += 1
        if e_idx < len(edge_times):
            dt = edge_times[e_idx] - sof
            if 0.0 <= dt <= max_window_s and e_idx not in used_edges:
                pairs.append((sof, edge_times[e_idx], dt))
                used_edges.add(e_idx)
                e_idx += 1

    unpaired_sofs = len(sofs) - len(pairs)
    unpaired_edges = len(edge_times) - len(used_edges)
    return pairs, unpaired_sofs, unpaired_edges


def measure_positive_pulses(dbg_ev: list[tuple[float, int]]) -> list[tuple[float, float]]:
    """Return list of (rise_time_s, pulse_width_us) for every 0 -> 1 -> 0 pulse."""
    pulses: list[tuple[float, float]] = []
    rise_t: float | None = None
    for i in range(len(dbg_ev)):
        t, lvl = dbg_ev[i]
        if lvl == 1 and (i == 0 or dbg_ev[i - 1][1] == 0):
            rise_t = t
        elif lvl == 0 and rise_t is not None:
            pulses.append((rise_t, (t - rise_t) * 1e6))
            rise_t = None
    return pulses


def main() -> int:
    ap = argparse.ArgumentParser(
        description="Analyze Logic 2 CSV exports for CAN estop disable latency and PB9 fast-loop width."
    )
    ap.add_argument("--digital", required=True, help="Logic 2 digital transition CSV path")
    ap.add_argument("--can", default="", help="Optional Logic 2 CAN Analyzer CSV path")
    ap.add_argument("--ch-can", default=None, help="CAN channel column name (default: auto CH0)")
    ap.add_argument("--ch-fault", default=None, help="G431 fault/MOE pin column name (default: auto CH1)")
    ap.add_argument("--ch-dbg", default=None, help="G431 PB9 debug pin column name (default: auto CH2)")
    ap.add_argument("--ch-f4", default=None, help="Optional F405 ENN/PB2 pin column name (default: auto CH3 if present)")
    ap.add_argument(
        "--f4-edge",
        choices=("rising", "falling"),
        default="rising",
        help="F405 disable edge: 'rising' for P5-1 TMC2209 ENN (default), 'falling' for MCU PB2",
    )
    ap.add_argument(
        "--trigger-mode",
        choices=("can", "pulse"),
        default="can",
        help="CH0 trigger mode: 'can' (500 kbps CAN 0x000 SOF) or 'pulse' (rising edge on G0B1 PA15)",
    )
    ap.add_argument("--bitrate", type=int, default=500_000, help="CAN bitrate for built-in decoder (default: 500000)")
    ap.add_argument(
        "--can-dominant",
        type=int,
        choices=(0, 1),
        default=0,
        help="Physical digital level of CAN dominant bit: 0 for CANL/RXD (default), 1 for CANH",
    )
    ap.add_argument("--max-window-ms", type=float, default=10.0, help="Max pairing window (ms, default: 10.0)")
    ap.add_argument("--kpi-ms", type=float, default=1.0, help="Estop KPI threshold (ms, default: 1.0)")
    ap.add_argument("--pb9-hard-us", type=float, default=50.0, help="PB9 full-ISR period hard budget (us, default: 50.0)")
    ap.add_argument("--pb9-ref-us", type=float, default=28.0, help="PB9 target ref (us, default: 28.0)")
    args = ap.parse_args()

    can_ev, fault_ev, dbg_ev, f4_ev = load_digital_transitions(
        Path(args.digital), args.ch_can, args.ch_fault, args.ch_dbg, args.ch_f4
    )

    if args.trigger_mode == "pulse":
        sofs = [
            can_ev[i][0]
            for i in range(1, len(can_ev))
            if can_ev[i - 1][1] == 0 and can_ev[i][1] == 1
        ]
        src_desc = "Digital rising edge on CH0 (G0B1 PA15 0x000 submit)"
        metric_label = "G0B1 PA15 (0x000 submit) -> G431 PA15 (MOE=0)"
        f4_label = f"G0B1 PA15 (0x000 submit) -> F405 ENN ({args.f4_edge})"
    elif args.can:
        sofs = load_can_estop_from_analyzer_csv(Path(args.can), target_id=0x000, target_cmd=0x01)
        src_desc = f"CAN Analyzer CSV ({Path(args.can).name})"
        metric_label = "0x000 SOF -> G431 PA15 falling"
        f4_label = f"0x000 SOF -> F405 ENN ({args.f4_edge})"
    else:
        sofs = decode_can_estop_from_digital(
            can_ev,
            bitrate=args.bitrate,
            dominant_level=args.can_dominant,
            target_id=0x000,
            target_cmd=0x01,
        )
        src_desc = f"Built-in {args.bitrate // 1000} kbps decoder (dominant={args.can_dominant})"
        metric_label = "0x000 SOF -> G431 PA15 falling"
        f4_label = f"0x000 SOF -> F405 ENN ({args.f4_edge})"

    def report_axis(title: str, pairs: list[tuple[float, float, float]], unp_trig: int, unp_edge: int) -> list[float]:
        dts = sorted(dt * 1e6 for _, _, dt in pairs)
        print(f"=== Estop Disable Latency ({title}) ===")
        print(f"Trigger source   : {src_desc}")
        print(f"Detected triggers: {len(sofs)}")
        print(f"Valid paired N   : {len(pairs)}")
        print(f"Unpaired trigger : {unp_trig}")
        print(f"Unpaired edge    : {unp_edge}")
        if dts:
            p50 = percentile_exact_rank(dts, 0.50)
            p95 = percentile_exact_rank(dts, 0.95)
            p99 = percentile_exact_rank(dts, 0.99)
            over_kpi = sum(1 for x in dts if x > args.kpi_ms * 1000.0)
            print(
                f"min={dts[0]:.2f} us | P50={p50:.2f} us | P95={p95:.2f} us | "
                f"P99={p99:.2f} us | max={dts[-1]:.2f} us ({dts[-1] / 1000.0:.4f} ms) | "
                f"mean={statistics.fmean(dts):.2f} us"
            )
            print(f"Exceed {args.kpi_ms:.2f} ms   : {over_kpi}")
        else:
            print("WARN: no valid trigger -> disable edge pairs found.")
        return dts

    pairs, unpaired_sofs, unpaired_falls = pair_estop_latencies(
        sofs, fault_ev, max_window_s=args.max_window_ms / 1000.0, edge="falling"
    )
    dts_us = report_axis(metric_label, pairs, unpaired_sofs, unpaired_falls)

    f4_dts_us: list[float] = []
    if f4_ev:
        print()
        f4_pairs, f4_unp_trig, f4_unp_edge = pair_estop_latencies(
            sofs, f4_ev, max_window_s=args.max_window_ms / 1000.0, edge=args.f4_edge
        )
        f4_dts_us = report_axis(f4_label, f4_pairs, f4_unp_trig, f4_unp_edge)

    print("\n=== Fast-Loop PB9 Positive Pulse Width ===")
    pulses = measure_positive_pulses(dbg_ev)
    if pulses:
        widths = sorted(w for _, w in pulses)
        max_t, max_w = max(pulses, key=lambda x: x[1])
        p50_w = percentile_exact_rank(widths, 0.50)
        p95_w = percentile_exact_rank(widths, 0.95)
        p99_w = percentile_exact_rank(widths, 0.99)
        over_ref = sum(1 for w in widths if w > args.pb9_ref_us)
        over_hard = sum(1 for w in widths if w > args.pb9_hard_us)
        print(f"Pulse count      : {len(widths)}")
        print(
            f"min={widths[0]:.2f} us | P50={p50_w:.2f} us | P95={p95_w:.2f} us | "
            f"P99={p99_w:.2f} us | max={max_w:.2f} us (at t={max_t:.6f} s)"
        )
        print(f"Exceed {args.pb9_ref_us:.1f} us   : {over_ref} | Exceed {args.pb9_hard_us:.1f} us (hard): {over_hard}")
    else:
        print("No PB9 pulses detected (channel absent or constant).")

    if dts_us or f4_dts_us:
        print("\n=== Markdown Summary ===")
        print("| Metric | N | min | P50 | P95 | P99 | max | Gate |")
        print("|---|---:|---:|---:|---:|---:|---:|---|")
        if dts_us:
            print(
                f"| {metric_label} | {len(dts_us)} | {dts_us[0]:.1f} us | "
                f"{percentile_exact_rank(dts_us, 0.50):.1f} us | {percentile_exact_rank(dts_us, 0.95):.1f} us | "
                f"{percentile_exact_rank(dts_us, 0.99):.1f} us | {dts_us[-1]:.1f} us | <= {args.kpi_ms:.1f} ms |"
            )
        if f4_dts_us:
            print(
                f"| {f4_label} | {len(f4_dts_us)} | {f4_dts_us[0]:.1f} us | "
                f"{percentile_exact_rank(f4_dts_us, 0.50):.1f} us | {percentile_exact_rank(f4_dts_us, 0.95):.1f} us | "
                f"{percentile_exact_rank(f4_dts_us, 0.99):.1f} us | {f4_dts_us[-1]:.1f} us | <= {args.kpi_ms:.1f} ms |"
            )
        if pulses:
            widths = sorted(w for _, w in pulses)
            print(
                f"| PB9 positive width | {len(widths)} | {widths[0]:.2f} us | "
                f"{percentile_exact_rank(widths, 0.50):.2f} us | {percentile_exact_rank(widths, 0.95):.2f} us | "
                f"{percentile_exact_rank(widths, 0.99):.2f} us | {widths[-1]:.2f} us | < {args.pb9_hard_us:.1f} us |"
            )

    return 0 if (dts_us or f4_dts_us) else 1


if __name__ == "__main__":
    sys.exit(main())
