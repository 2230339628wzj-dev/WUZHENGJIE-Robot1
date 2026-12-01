#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
YDLIDAR T-mini Plus bench tool.

Features
  * auto-detect USB serial port, 230400 8N1
  * query model / firmware / health
  * start / stop scan, live packet statistics
  * front-sector target extraction (distance + angle + cluster size)
  * optional live polar plot
  * CSV logging and JSON summary
  * self-test with the packet example from the YDLIDAR manual

Examples
  python lidar_tool.py --list
  python lidar_tool.py --port COM5 --duration 20
  python lidar_tool.py --port COM5 --plot
  python lidar_tool.py --port COM5 --csv lidar.csv --summary run.json
  python lidar_tool.py --self-test
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import statistics
import sys
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Deque, Iterable, List, Optional, Sequence, Tuple

try:
    import serial
    from serial.tools import list_ports
except ImportError:  # pragma: no cover
    serial = None
    list_ports = None


# ---------------------------------------------------------------------------
# Protocol constants
# ---------------------------------------------------------------------------

CMD_STOP = b"\xA5\x65"
CMD_START = b"\xA5\x60"
CMD_INFO = b"\xA5\x90"
CMD_HEALTH = b"\xA5\x92"

HEADER = b"\xAA\x55"
HEADER_SIZE = 10
SAMPLE_SIZE = 3

MODEL_NAMES = {
    140: "T-mini",
    150: "T-mini Pro",
    151: "T-mini Plus",
    152: "T-mini Plus SH",
}


# ---------------------------------------------------------------------------
# Data types
# ---------------------------------------------------------------------------

@dataclass
class Point:
    angle_deg: float
    dist_m: float
    intensity: int
    flag: int


@dataclass
class Packet:
    ct: int
    is_start: bool
    fsa_deg: float
    lsa_deg: float
    points: List[Point]
    timestamp_ms: float


@dataclass
class Cluster:
    distance_m: float
    angle_deg: float
    bins: int
    width_deg: float


@dataclass
class RawTarget:
    valid: bool = False
    distance_m: float = 0.0
    angle_deg: float = 0.0
    bins: int = 0
    clusters: int = 0
    nearest: Optional[Cluster] = None
    largest: Optional[Cluster] = None


@dataclass
class ScanResult:
    scan_id: int
    timestamp_ms: float
    hz: float
    points: int
    raw: RawTarget
    target_valid: bool
    target_distance_m: float
    target_angle_deg: float
    target_bins: int
    clusters: List[Cluster]
    bins: List[Optional[Point]]
    raw_points: List[Point] = field(default_factory=list)


# ---------------------------------------------------------------------------
# Packet parser
# ---------------------------------------------------------------------------

class TminiParser:
    """Incremental parser for T-mini Plus point packets."""

    def __init__(self) -> None:
        self.buf = bytearray()
        self.packets_ok = 0
        self.packets_bad = 0
        self.bytes_in = 0
        self.last_error = ""
        self._last_interval_cdeg = 64.0
        self.last_packet_ms = 0.0

    @staticmethod
    def checksum_ok(raw: bytes, lsn: int) -> bool:
        cs = 0x55AA
        cs ^= raw[2] | (raw[3] << 8)  # CT, LSN
        cs ^= raw[4] | (raw[5] << 8)  # FSA raw
        cs ^= raw[6] | (raw[7] << 8)  # LSA raw
        for i in range(lsn):
            base = HEADER_SIZE + i * SAMPLE_SIZE
            b0, b1, b2 = raw[base], raw[base + 1], raw[base + 2]
            cs ^= b0
            cs ^= b1 | (b2 << 8)
        cs &= 0xFFFF
        return cs == (raw[8] | (raw[9] << 8))

    def _decode(self, raw: bytes, lsn: int, timestamp_ms: float) -> Packet:
        fsa_raw = raw[4] | (raw[5] << 8)
        lsa_raw = raw[6] | (raw[7] << 8)
        fsa_c = fsa_raw >> 1  # 1/64 degree
        lsa_c = lsa_raw >> 1

        if lsn <= 1:
            interval_c = 0.0
        else:
            span = float(lsa_c - fsa_c)
            if span < 0.0:
                span += 360.0 * 64.0
            interval_c = span / float(lsn - 1)
            # A single step should be < 10 deg. Otherwise the packet is
            # suspicious (lost packet / wrong synchronization); reuse the
            # previous good step instead of interpolating across a gap.
            if interval_c < 0.0 or interval_c > 10.0 * 64.0:
                interval_c = self._last_interval_cdeg
            else:
                self._last_interval_cdeg = interval_c

        points: List[Point] = []
        for i in range(lsn):
            base = HEADER_SIZE + i * SAMPLE_SIZE
            intensity = raw[base]
            b1 = raw[base + 1]
            b2 = raw[base + 2]
            raw_dist = b1 | (b2 << 8)
            dist_mm = raw_dist >> 2
            flag = b1 & 0x03
            angle_c = (fsa_c + interval_c * i) % (360.0 * 64.0)
            points.append(
                Point(
                    angle_deg=angle_c / 64.0,
                    dist_m=dist_mm / 1000.0,
                    intensity=intensity,
                    flag=flag,
                )
            )

        return Packet(
            ct=raw[2],
            is_start=bool(raw[2] & 0x01),
            fsa_deg=fsa_c / 64.0,
            lsa_deg=lsa_c / 64.0,
            points=points,
            timestamp_ms=timestamp_ms,
        )

    def feed(self, data: bytes, timestamp_ms: Optional[float] = None) -> List[Packet]:
        if timestamp_ms is None:
            timestamp_ms = time.monotonic() * 1000.0

        self.bytes_in += len(data)
        self.buf.extend(data)
        self.last_packet_ms = timestamp_ms
        out: List[Packet] = []

        while True:
            idx = self.buf.find(HEADER)
            if idx < 0:
                # Keep a trailing 0xAA; 0x55 may arrive in the next chunk.
                if self.buf and self.buf[-1] == 0xAA:
                    del self.buf[:-1]
                else:
                    self.buf.clear()
                break

            if idx > 0:
                del self.buf[:idx]

            if len(self.buf) < HEADER_SIZE:
                break

            lsn = self.buf[3]
            if lsn == 0:
                self.packets_bad += 1
                self.last_error = "LSN=0"
                del self.buf[0]
                continue

            total = HEADER_SIZE + SAMPLE_SIZE * lsn
            if len(self.buf) < total:
                break

            raw = bytes(self.buf[:total])
            if not self.checksum_ok(raw, lsn):
                self.packets_bad += 1
                self.last_error = "checksum"
                del self.buf[0]
                continue

            # FSA/LSA low bit is the angle check bit and is fixed to 1.
            if (raw[4] & 0x01) == 0 or (raw[6] & 0x01) == 0:
                self.packets_bad += 1
                self.last_error = "angle check bit"
                del self.buf[0]
                continue

            self.packets_ok += 1
            out.append(self._decode(raw, lsn, timestamp_ms))
            del self.buf[:total]

        # Safety valve: never let a broken stream grow without bound.
        if len(self.buf) > 4096:
            self.buf.clear()
            self.packets_bad += 1
            self.last_error = "rx overflow"

        return out


# ---------------------------------------------------------------------------
# Scan tracker + front-sector target extraction
# ---------------------------------------------------------------------------

def _wrap180(angle: float) -> float:
    return (angle + 180.0) % 360.0 - 180.0


class ScanTracker:
    """Collect one revolution, build a 1-degree map, extract a target."""

    def __init__(
        self,
        sector_half_deg: float = 60.0,
        min_dist_m: float = 1.0,
        max_dist_m: float = 8.0,
        min_cluster_bins: int = 6,
        max_cluster_bins: int = 35,
        cluster_gap_deg: float = 3.0,
        cluster_gap_m: float = 0.8,
        forward_offset_deg: float = 0.0,
        filter_flags: bool = True,
        debounce_frames: int = 3,
        ema_alpha: float = 0.35,
        target_hold_ms: float = 300.0,
    ) -> None:
        self.sector_half_deg = float(sector_half_deg)
        self.min_dist_m = float(min_dist_m)
        self.max_dist_m = float(max_dist_m)
        self.min_cluster_bins = int(min_cluster_bins)
        self.max_cluster_bins = int(max_cluster_bins)
        self.cluster_gap_deg = float(cluster_gap_deg)
        self.cluster_gap_m = float(cluster_gap_m)
        self.forward_offset_deg = float(forward_offset_deg)
        self.filter_flags = bool(filter_flags)
        self.debounce_frames = int(debounce_frames)
        self.ema_alpha = float(ema_alpha)
        self.target_hold_ms = float(target_hold_ms)

        self.points: List[Point] = []
        self.scan_id = 0
        self.scan_start_ms: Optional[float] = None
        self.prev_start_ms: Optional[float] = None
        self.scan_intervals: Deque[float] = deque(maxlen=20)
        self.scan_point_counts: Deque[int] = deque(maxlen=20)
        self.points_total = 0
        self.scans = 0
        self.last_result: Optional[ScanResult] = None
        self.result_seq = 0

        self.filtered_valid = False
        self.target_valid = False
        self.filtered_dist = 0.0
        self.filtered_angle = 0.0
        self.good_frames = 0
        self.last_target_ms = 0.0

    # -- collecting -------------------------------------------------------
    def begin_scan(self, pkt: Packet) -> None:
        if self.points:
            self._finish(pkt.timestamp_ms)
        self.scan_id += 1
        self.scan_start_ms = pkt.timestamp_ms
        self.points = []
        self._add_points(pkt.points)

    def add_packet(self, pkt: Packet) -> None:
        if not self.points:
            # Data started mid-revolution; create a partial scan. It will be
            # replaced/finalized when the next ring-start packet arrives.
            self.scan_id += 1
            self.scan_start_ms = pkt.timestamp_ms
        self._add_points(pkt.points)

    def _add_points(self, points: Iterable[Point]) -> None:
        for p in points:
            self.points.append(p)
            self.points_total += 1

    # -- extraction -------------------------------------------------------
    def _extract(self, bins: Sequence[Optional[Point]]) -> Tuple[RawTarget, List[Cluster]]:
        half = max(0, min(180, int(round(self.sector_half_deg))))
        off = int(round(self.forward_offset_deg)) % 360

        clusters: List[Cluster] = []
        current: List[Tuple[int, Point]] = []
        last_rel: Optional[int] = None

        def close() -> None:
            nonlocal current
            if (len(current) >= self.min_cluster_bins and
                    (self.max_cluster_bins <= 0 or len(current) <= self.max_cluster_bins)):
                dists = [p.dist_m for _, p in current]
                rels = [rel for rel, _ in current]
                clusters.append(
                    Cluster(
                        distance_m=float(statistics.median(dists)),
                        angle_deg=(min(rels) + max(rels)) * 0.5,
                        bins=len(current),
                        width_deg=float(max(rels) - min(rels)),
                    )
                )
            current = []

        for rel in range(-half, half + 1):
            p = bins[(off + rel) % 360]
            if p is None:
                close()
                last_rel = None
                continue
            if not (self.min_dist_m <= p.dist_m <= self.max_dist_m):
                close()
                last_rel = None
                continue
            if self.filter_flags and p.flag in (2, 3):
                close()
                last_rel = None
                continue

            if not current:
                current = [(rel, p)]
            else:
                mean = sum(q.dist_m for _, q in current) / len(current)
                angular_gap = rel - (last_rel if last_rel is not None else rel)
                if (
                    angular_gap > self.cluster_gap_deg
                    or abs(p.dist_m - mean) > self.cluster_gap_m
                ):
                    close()
                    current = [(rel, p)]
                else:
                    current.append((rel, p))
            last_rel = rel

        close()

        raw = RawTarget()
        raw.clusters = len(clusters)
        if clusters:
            raw.nearest = min(clusters, key=lambda c: c.distance_m)
            raw.largest = max(clusters, key=lambda c: c.bins)
            raw.valid = True
            raw.distance_m = raw.nearest.distance_m
            raw.angle_deg = raw.nearest.angle_deg
            raw.bins = raw.nearest.bins
        return raw, clusters

    def _finish(self, now_ms: float) -> None:
        if len(self.points) < 30:
            self.points = []
            return

        if self.prev_start_ms is not None:
            dt = (self.scan_start_ms - self.prev_start_ms) / 1000.0
            if 0.03 <= dt <= 1.0:
                self.scan_intervals.append(dt)
                self.scan_point_counts.append(len(self.points))
        self.prev_start_ms = self.scan_start_ms

        bins: List[Optional[Point]] = [None] * 360
        for p in self.points:
            if p.dist_m <= 0.0:
                continue
            idx = int(p.angle_deg) % 360
            old = bins[idx]
            if old is None or p.dist_m < old.dist_m:
                bins[idx] = p

        raw, clusters = self._extract(bins)
        self.scans += 1

        # Temporal filter: debounce + EMA + dropout hold.
        if raw.valid:
            if not self.filtered_valid:
                self.filtered_dist = raw.distance_m
                self.filtered_angle = raw.angle_deg
                self.filtered_valid = True
                self.good_frames = 1
            else:
                a = max(0.05, min(1.0, self.ema_alpha))
                self.filtered_dist = a * raw.distance_m + (1.0 - a) * self.filtered_dist
                self.filtered_angle = a * raw.angle_deg + (1.0 - a) * self.filtered_angle
                self.good_frames = min(255, self.good_frames + 1)
            self.last_target_ms = now_ms
            self.target_valid = self.good_frames >= self.debounce_frames
        else:
            self.good_frames = max(0, self.good_frames - 1)
            if (not self.filtered_valid) or (now_ms - self.last_target_ms > self.target_hold_ms):
                self.filtered_valid = False
                self.target_valid = False

        hz = 0.0
        if self.scan_intervals:
            hz = 1.0 / statistics.median(self.scan_intervals)

        result = ScanResult(
            scan_id=self.scan_id,
            timestamp_ms=now_ms,
            hz=hz,
            points=len(self.points),
            raw=raw,
            target_valid=self.target_valid,
            target_distance_m=self.filtered_dist,
            target_angle_deg=self.filtered_angle,
            target_bins=raw.bins,
            clusters=clusters,
            bins=bins,
            raw_points=list(self.points),
        )
        self.last_result = result
        self.result_seq += 1
        self.points = []

    def tick(self, now_ms: float) -> None:
        if self.filtered_valid and now_ms - self.last_target_ms > self.target_hold_ms:
            self.filtered_valid = False
            self.target_valid = False

    def point_rate(self) -> float:
        if not self.scan_intervals:
            return 0.0
        n = min(len(self.scan_intervals), len(self.scan_point_counts))
        dt = sum(list(self.scan_intervals)[-n:])
        pts = sum(list(self.scan_point_counts)[-n:])
        return pts / dt if dt > 0 else 0.0


# ---------------------------------------------------------------------------
# Serial helpers
# ---------------------------------------------------------------------------

def find_ports() -> List[str]:
    if list_ports is None:
        return []
    ports = list(list_ports.comports())
    if not ports:
        return []

    def score(port) -> int:
        text = f"{port.device} {port.description} {port.manufacturer}".lower()
        for i, key in enumerate(("cp210", "silicon labs", "ch340", "ch341", "usb-serial", "usb serial")):
            if key in text:
                return 100 - i
        return 0

    ports.sort(key=score, reverse=True)
    return [p.device for p in ports]


def print_ports() -> None:
    if list_ports is None:
        print("pyserial is not installed. Run: python -m pip install pyserial")
        return
    ports = list(list_ports.comports())
    if not ports:
        print("No serial port found. Check the USB-serial driver and cable.")
        return
    for p in ports:
        print(f"{p.device:10s} {p.description}  [{p.hwid}]")


def open_port(name: str, baud: int) -> "serial.Serial":
    ser = serial.Serial(
        port=name,
        baudrate=baud,
        bytesize=serial.EIGHTBITS,
        parity=serial.PARITY_NONE,
        stopbits=serial.STOPBITS_ONE,
        timeout=0.05,
        write_timeout=0.5,
        xonxoff=False,
        rtscts=False,
        dsrdtr=False,
    )
    ser.reset_input_buffer()
    ser.reset_output_buffer()
    return ser


def read_response(ser: "serial.Serial", timeout: float = 0.8) -> Optional[Tuple[int, int, bytes]]:
    """Read one A5 5A single-response frame. Returns (mode, type, content)."""
    deadline = time.monotonic() + timeout
    buf = bytearray()
    while time.monotonic() < deadline:
        chunk = ser.read(ser.in_waiting or 1)
        if chunk:
            buf.extend(chunk)
        idx = buf.find(b"\xA5\x5A")
        if idx < 0:
            continue
        if len(buf) < idx + 7:
            continue
        hdr = buf[idx:idx + 7]
        word = int.from_bytes(hdr[2:6], "little")
        length = word & 0x3FFFFFFF
        mode = (word >> 30) & 0x03
        typ = hdr[6]
        if len(buf) >= idx + 7 + length:
            return mode, typ, bytes(buf[idx + 7:idx + 7 + length])
    return None


def query_device(ser: "serial.Serial") -> Tuple[Optional[dict], Optional[dict]]:
    info = None
    health = None

    ser.reset_input_buffer()
    ser.write(CMD_INFO)
    ser.flush()
    resp = read_response(ser)
    if resp:
        mode, typ, content = resp
        if typ == 0x04 and len(content) >= 20:
            model = content[0]
            fw = content[1] | (content[2] << 8)
            info = {
                "model_code": model,
                "model": MODEL_NAMES.get(model, f"unknown({model})"),
                "firmware": f"{fw >> 8}.{fw & 0xFF}",
                "hardware": content[3],
                "serial": content[4:20].hex().upper(),
                "mode": mode,
            }

    ser.reset_input_buffer()
    ser.write(CMD_HEALTH)
    ser.flush()
    resp = read_response(ser)
    if resp:
        mode, typ, content = resp
        if typ == 0x06 and len(content) >= 3:
            status = content[0]
            err = content[1] | (content[2] << 8)
            health = {
                "status": status,
                "error_code": err,
                "bits": [bool(status & (1 << b)) for b in range(6)],
                "mode": mode,
            }

    return info, health


def format_health(health: Optional[dict]) -> str:
    if not health:
        return "health: no response"
    names = ["Sensor", "Encoder", "WiFiPower", "LaserPD", "LaserLD", "Data"]
    bad = [names[i] for i, v in enumerate(health["bits"]) if v]
    if not bad:
        return f"health: OK (status=0x{health['status']:02X})"
    return (
        f"health: FAULT {','.join(bad)} "
        f"(status=0x{health['status']:02X}, err=0x{health['error_code']:04X})"
    )


# ---------------------------------------------------------------------------
# Live plot
# ---------------------------------------------------------------------------

class LivePlot:
    def __init__(self, max_dist_m: float) -> None:
        import matplotlib.pyplot as plt

        self.plt = plt
        self.max_dist_m = max_dist_m
        plt.ion()
        self.fig = plt.figure(figsize=(7.2, 6.0))
        self.ax = self.fig.add_subplot(111, projection="polar")
        self.ax.set_theta_zero_location("N")
        self.ax.set_theta_direction(-1)
        self.ax.set_thetamin(-90)
        self.ax.set_thetamax(90)
        self.ax.set_rlim(0, max_dist_m * 1.05)
        rticks = [r for r in (1, 2, 3, 4, 5, 6, 8, 10, 15, 20) if r <= max_dist_m]
        self.ax.set_rticks(rticks)
        self.ax.set_rlabel_position(75)
        self.ax.grid(True, alpha=0.35)
        self.ax.set_title("T-mini Plus  (0 deg = front)", pad=18)
        self._text = self.fig.text(0.02, 0.02, "", fontsize=9, family="monospace")

    def _reset_axes(self, sector_half: float) -> None:
        self.ax.clear()
        self.ax.set_theta_zero_location("N")
        self.ax.set_theta_direction(-1)
        self.ax.set_thetamin(-90)
        self.ax.set_thetamax(90)
        self.ax.set_rlim(0, self.max_dist_m * 1.05)
        rticks = [r for r in (1, 2, 3, 4, 5, 6, 8, 10, 15, 20) if r <= self.max_dist_m]
        self.ax.set_rticks(rticks)
        self.ax.set_rlabel_position(75)
        self.ax.grid(True, alpha=0.35)
        self.ax.set_title("T-mini Plus  (0 deg = front)", pad=18)

        # Sector boundaries.
        for ang in (-sector_half, sector_half):
            self.ax.plot(
                [math.radians(ang), math.radians(ang)],
                [0.0, self.max_dist_m],
                color="tab:blue",
                alpha=0.25,
                linewidth=1.0,
            )

    def update(self, result: ScanResult, packet_ok: int, packet_bad: int,
               sector_half: float) -> None:
        self._reset_axes(sector_half)

        angles = []
        dists = []
        colors = []
        for p in result.raw_points:
            if p.dist_m <= 0:
                continue
            angles.append(math.radians(p.angle_deg))
            dists.append(p.dist_m)
            colors.append("tab:orange" if p.flag in (2, 3) else "tab:green")
        if angles:
            self.ax.scatter(angles, dists, c=colors, s=5, alpha=0.8, linewidths=0)

        if result.target_valid:
            self.ax.scatter(
                [math.radians(result.target_angle_deg)],
                [result.target_distance_m],
                c="red",
                s=90,
                marker="x",
                linewidths=2.0,
                zorder=5,
            )
            target_txt = (
                f"TARGET {result.target_distance_m:5.2f} m  "
                f"{result.target_angle_deg:+5.1f} deg  "
                f"({result.target_bins} bins)"
            )
        elif result.raw.valid:
            target_txt = (
                f"raw    {result.raw.distance_m:5.2f} m  "
                f"{result.raw.angle_deg:+5.1f} deg  (warming up)"
            )
        else:
            target_txt = "TARGET ---"

        self._text.set_text(
            f"{target_txt}\n"
            f"scan {result.hz:4.1f} Hz   points {result.points:4d}   "
            f"scans {result.scan_id:5d}   pkt {packet_ok}/{packet_bad}"
        )
        self.fig.canvas.draw_idle()
        self.fig.canvas.flush_events()
        self.plt.pause(0.001)

    def close(self) -> None:
        self.plt.ioff()
        self.plt.close(self.fig)


# ---------------------------------------------------------------------------
# CSV / summary
# ---------------------------------------------------------------------------

class CsvLogger:
    def __init__(self, path: str) -> None:
        parent = os.path.dirname(os.path.abspath(path))
        if parent:
            os.makedirs(parent, exist_ok=True)
        self.file = open(path, "w", newline="", encoding="utf-8")
        self.writer = csv.writer(self.file)
        self.writer.writerow(
            ["timestamp_ms", "scan_id", "angle_deg", "distance_m", "intensity", "flag"]
        )
        self.rows = 0

    def write(self, scan_id: int, pkt: Packet) -> None:
        for p in pkt.points:
            self.writer.writerow(
                [f"{pkt.timestamp_ms:.1f}", scan_id, f"{p.angle_deg:.2f}",
                 f"{p.dist_m:.4f}", p.intensity, p.flag]
            )
            self.rows += 1

    def close(self) -> None:
        self.file.close()


# ---------------------------------------------------------------------------
# Main run loop
# ---------------------------------------------------------------------------

def run(args: argparse.Namespace) -> int:
    if serial is None:
        print("pyserial is not installed. Run: python -m pip install pyserial")
        return 2

    port = args.port
    if not port:
        ports = find_ports()
        if len(ports) == 1:
            port = ports[0]
            print(f"Auto-selected {port}")
        elif not ports:
            print("No serial port found. Use --list to inspect ports.")
            return 2
        else:
            print("Multiple serial ports found, choose one with --port:")
            print_ports()
            return 2

    print(f"Opening {port} @ {args.baud} 8N1 ...")
    try:
        ser = open_port(port, args.baud)
    except Exception as exc:
        print(f"Cannot open {port}: {exc}")
        return 2

    # Send stop first unless we are pure listen-only. This makes the lidar
    # idle even if a previous session left it scanning, so the single-response
    # queries are clean.
    if not (args.no_start and args.no_query):
        ser.write(CMD_STOP)
        ser.flush()
        time.sleep(0.15)
        ser.reset_input_buffer()

    info = health = None
    if not args.no_query:
        info, health = query_device(ser)
        if info:
            print(
                f"Device: {info['model']}  fw {info['firmware']}  "
                f"hw {info['hardware']}  sn {info['serial']}"
            )
        else:
            print("Device info: no response (check TX/RX and 5V supply)")
        print(format_health(health))

    if not args.no_start:
        ser.reset_input_buffer()
        ser.write(CMD_START)
        ser.flush()
        print("Scan started. Waiting for packets ...")

    parser = TminiParser()
    tracker = ScanTracker(
        sector_half_deg=args.sector,
        min_dist_m=args.min_dist,
        max_dist_m=args.max_dist,
        min_cluster_bins=args.min_points,
        max_cluster_bins=args.max_points,
        cluster_gap_deg=args.gap_deg,
        cluster_gap_m=args.gap_m,
        forward_offset_deg=args.forward,
        filter_flags=not args.no_flag_filter,
        debounce_frames=args.debounce,
        ema_alpha=args.ema,
        target_hold_ms=args.hold,
    )

    csv_logger = CsvLogger(args.csv) if args.csv else None
    plot = LivePlot(args.max_dist) if args.plot else None
    last_result_seq = -1
    last_report = 0.0
    last_plot = 0.0
    start_time = time.monotonic()
    end_time = start_time + args.duration if args.duration > 0 else None
    last_tick = 0.0
    interrupted = False

    print(
        f"Sector +-{args.sector:.0f} deg, window {args.min_dist:.2f}-{args.max_dist:.2f} m, "
        f"cluster {args.min_points}-{args.max_points} bins. Ctrl+C to stop."
    )
    print()

    try:
        while True:
            now = time.monotonic()
            now_ms = now * 1000.0
            if end_time is not None and now >= end_time:
                break

            chunk = ser.read(ser.in_waiting or 1)
            if chunk:
                packets = parser.feed(chunk, now_ms)
                for pkt in packets:
                    if pkt.is_start:
                        tracker.begin_scan(pkt)
                    else:
                        tracker.add_packet(pkt)
                    if csv_logger is not None:
                        csv_logger.write(tracker.scan_id, pkt)

            if now - last_tick >= 0.01:
                tracker.tick(now_ms)
                last_tick = now

            if plot is not None and tracker.result_seq != last_result_seq:
                if now - last_plot >= 0.10 and tracker.last_result is not None:
                    plot.update(
                        tracker.last_result,
                        parser.packets_ok,
                        parser.packets_bad,
                        args.sector,
                    )
                    last_plot = now
                    last_result_seq = tracker.result_seq

            if now - last_report >= args.report:
                last_report = now
                res = tracker.last_result
                if res is None:
                    print(
                        f"[{now - start_time:5.1f}s] waiting ... "
                        f"bytes {parser.bytes_in} pkt {parser.packets_ok}/{parser.packets_bad}"
                    )
                else:
                    if res.target_valid:
                        tgt = (
                            f"target {res.target_distance_m:5.2f} m "
                            f"{res.target_angle_deg:+5.1f} deg "
                            f"({res.target_bins} bins)"
                        )
                    elif res.raw.valid:
                        tgt = (
                            f"raw    {res.raw.distance_m:5.2f} m "
                            f"{res.raw.angle_deg:+5.1f} deg (warming)"
                        )
                    else:
                        tgt = "target ---"
                    rate = tracker.point_rate()
                    print(
                        f"[{now - start_time:5.1f}s] {res.hz:4.1f} Hz  "
                        f"{rate:5.0f} pts/s  {tgt}  "
                        f"pkt {parser.packets_ok}/{parser.packets_bad}"
                    )
    except KeyboardInterrupt:
        interrupted = True
        print("\nInterrupted by user.")
    finally:
        try:
            ser.write(CMD_STOP)
            ser.flush()
        except Exception:
            pass
        ser.close()
        if csv_logger is not None:
            csv_logger.close()
        if plot is not None:
            plot.close()

    res = tracker.last_result
    elapsed = time.monotonic() - start_time
    print()
    print("=== summary ===")
    print(f"duration       : {elapsed:.1f} s")
    print(f"packets        : {parser.packets_ok} ok / {parser.packets_bad} bad")
    print(f"bytes          : {parser.bytes_in}")
    print(f"scans          : {tracker.scans}")
    if res is not None:
        print(f"scan rate      : {res.hz:.2f} Hz (last scan)")
        print(f"points         : {res.points} (last scan), {tracker.points_total} total")
        if res.target_valid:
            print(
                f"last target    : {res.target_distance_m:.2f} m @ "
                f"{res.target_angle_deg:+.1f} deg ({res.target_bins} bins)"
            )
        elif res.raw.valid:
            print(
                f"last raw       : {res.raw.distance_m:.2f} m @ "
                f"{res.raw.angle_deg:+.1f} deg (not debounced)"
            )
        else:
            print("last target    : none")
    if args.csv:
        print(f"csv            : {args.csv}")
    if args.summary:
        payload = {
            "port": port,
            "baud": args.baud,
            "duration_s": elapsed,
            "config": {
                "sector_half_deg": args.sector,
                "min_dist_m": args.min_dist,
                "max_dist_m": args.max_dist,
                "min_cluster_bins": args.min_points,
                "forward_offset_deg": args.forward,
                "filter_flags": not args.no_flag_filter,
            },
            "device": info,
            "health": health,
            "packets_ok": parser.packets_ok,
            "packets_bad": parser.packets_bad,
            "bytes": parser.bytes_in,
            "scans": tracker.scans,
            "last_result": None if res is None else {
                "scan_id": res.scan_id,
                "hz": res.hz,
                "points": res.points,
                "raw_valid": res.raw.valid,
                "raw_distance_m": res.raw.distance_m,
                "raw_angle_deg": res.raw.angle_deg,
                "target_valid": res.target_valid,
                "target_distance_m": res.target_distance_m,
                "target_angle_deg": res.target_angle_deg,
                "target_bins": res.target_bins,
                "clusters": [
                    {
                        "distance_m": c.distance_m,
                        "angle_deg": c.angle_deg,
                        "bins": c.bins,
                        "width_deg": c.width_deg,
                    }
                    for c in res.clusters
                ],
            },
        }
        parent = os.path.dirname(os.path.abspath(args.summary))
        if parent:
            os.makedirs(parent, exist_ok=True)
        with open(args.summary, "w", encoding="utf-8") as f:
            json.dump(payload, f, indent=2, ensure_ascii=False)
        print(f"summary        : {args.summary}")

    if interrupted:
        return 130
    if parser.packets_ok == 0:
        print("\nNo valid point packet received. Check wiring, 5V supply, and baud rate.")
        return 1
    return 0


# ---------------------------------------------------------------------------
# Self-test (no hardware)
# ---------------------------------------------------------------------------

MANUAL_SAMPLE = bytes.fromhex(
    "AA 55 20 13 95 A9 63 00 5A E8 01 08 B9 01 AC B8 01 F8 B6 01 88 B5 "
    "01 58 AE 01 C0 AB 01 04 AA 01 78 A9 01 34 A9 01 C4 AD 01 34 AF 01 "
    "78 AE 01 2C AD 01 02 00 00 62 AD 01 60 AD 01 F0 AB 01 88 AD 01 FE AD"
)


def build_packet(ct: int, points: Sequence[Tuple[float, float, int, int]]) -> bytes:
    """Build one point packet. points: (angle_deg, dist_m, intensity, flag)."""
    n = len(points)
    fsa_raw = (int(round(points[0][0] * 64.0)) << 1) | 1
    lsa_raw = (int(round(points[-1][0] * 64.0)) << 1) | 1
    body = bytearray()
    for _, dist_m, intensity, flag in points:
        raw = (int(round(dist_m * 1000.0)) << 2) | (flag & 0x03)
        body += bytes([intensity & 0xFF, raw & 0xFF, (raw >> 8) & 0xFF])
    raw = bytearray([0xAA, 0x55, ct, n, fsa_raw & 0xFF, fsa_raw >> 8,
                     lsa_raw & 0xFF, lsa_raw >> 8, 0, 0])
    raw += body
    cs = 0x55AA
    cs ^= raw[2] | (raw[3] << 8)
    cs ^= raw[4] | (raw[5] << 8)
    cs ^= raw[6] | (raw[7] << 8)
    for i in range(n):
        base = 10 + 3 * i
        cs ^= raw[base]
        cs ^= raw[base + 1] | (raw[base + 2] << 8)
    cs &= 0xFFFF
    raw[8] = cs & 0xFF
    raw[9] = cs >> 8
    return bytes(raw)


def self_test() -> int:
    failures = 0

    def check(cond: bool, msg: str) -> None:
        nonlocal failures
        if not cond:
            print(f"FAIL: {msg}")
            failures += 1

    # 1. Manual sample packet.
    parser = TminiParser()
    packets = parser.feed(MANUAL_SAMPLE, 0.0)
    check(parser.packets_ok == 1, "manual sample: one packet")
    check(parser.packets_bad == 0, "manual sample: no bad packet")
    check(len(packets) == 1 and len(packets[0].points) == 19, "manual sample: 19 points")
    if packets:
        p0 = packets[0].points[0]
        pl = packets[0].points[-1]
        check(abs(p0.angle_deg - 339.15625) < 1e-3, "manual sample: first angle")
        check(abs(pl.angle_deg - 0.765625) < 1e-3, "manual sample: last angle")
        check(abs(p0.dist_m - 11.842) < 1e-3, "manual sample: first distance")
        check(abs(pl.dist_m - 11.135) < 1e-3, "manual sample: last distance")
        check(p0.flag == 0, "manual sample: first flag")
        check(packets[0].points[13].flag == 2, "manual sample: flag 2 sample")

    # 2. Corrupted checksum.
    parser = TminiParser()
    bad = bytearray(MANUAL_SAMPLE)
    bad[8] ^= 0xFF
    parser.feed(bytes(bad), 0.0)
    check(parser.packets_ok == 0 and parser.packets_bad >= 1, "bad checksum rejected")

    # 3. Synthetic revolution with a 3 m "human" in front of a 6 m wall.
    tracker = ScanTracker(sector_half_deg=60, min_dist_m=1.0, max_dist_m=8.0,
                          min_cluster_bins=4, debounce_frames=3)
    parser = TminiParser()
    t = 0.0
    for rev in range(5):
        t += 100.0
        start_pkt = parser.feed(
            build_packet(0x21, [(0.0, 3.0, 100, 0)]), t)[0]
        tracker.begin_scan(start_pkt)
        for a0 in range(1, 360, 20):
            count = min(20, 360 - a0)
            pts = []
            for i in range(count):
                a = a0 + i
                human = (a <= 10 or a >= 350)
                pts.append((float(a), 3.0 if human else 6.0, 100, 0))
            pkts = parser.feed(build_packet(0x20, pts), t + 1.0)
            for pkt in pkts:
                tracker.add_packet(pkt)
    check(parser.packets_bad == 0, "synthetic: no bad packets")
    res = tracker.last_result
    check(res is not None, "synthetic: result produced")
    if res is not None:
        check(res.raw.valid, "synthetic: raw target found")
        check(abs(res.raw.distance_m - 3.0) < 0.05, "synthetic: raw distance 3 m")
        check(abs(res.raw.angle_deg) < 1.5, "synthetic: raw angle near 0")
        check(res.target_valid, "synthetic: target debounced")
        check(abs(res.target_distance_m - 3.0) < 0.1, "synthetic: filtered distance")
        check(res.raw.clusters >= 1, "synthetic: at least one valid cluster")

    # 4. Byte-by-byte feed (header split across reads).
    parser = TminiParser()
    got = []
    for b in MANUAL_SAMPLE:
        got.extend(parser.feed(bytes([b]), 0.0))
    check(parser.packets_ok == 1 and len(got) == 1, "byte-by-byte feed")

    if failures == 0:
        print("SELF-TEST PASSED")
        return 0
    print(f"SELF-TEST: {failures} failure(s)")
    return 1


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------

def parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(
        description="YDLIDAR T-mini Plus bench tool",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    p.add_argument("--port", help="serial port, e.g. COM5")
    p.add_argument("--baud", type=int, default=230400)
    p.add_argument("--duration", type=float, default=0.0,
                   help="seconds to run; 0 = until Ctrl+C")
    p.add_argument("--sector", type=float, default=60.0,
                   help="front sector half-width in degrees")
    p.add_argument("--min-dist", type=float, default=1.0, help="minimum target distance (m)")
    p.add_argument("--max-dist", type=float, default=8.0, help="maximum target distance (m)")
    p.add_argument("--min-points", type=int, default=6,
                   help="minimum 1-degree bins in a valid cluster")
    p.add_argument("--max-points", type=int, default=35,
                   help="maximum 1-degree bins; rejects walls/background (0=off)")
    p.add_argument("--gap-deg", type=float, default=3.0,
                   help="maximum angular gap inside a cluster (deg)")
    p.add_argument("--gap-m", type=float, default=0.8,
                   help="maximum range jump inside a cluster (m)")
    p.add_argument("--forward", type=float, default=0.0,
                   help="mechanical forward direction in lidar frame (deg)")
    p.add_argument("--no-flag-filter", action="store_true",
                   help="keep flag 2/3 points (interference)")
    p.add_argument("--debounce", type=int, default=3,
                   help="consecutive scans before target is valid")
    p.add_argument("--ema", type=float, default=0.35, help="EMA alpha (0..1)")
    p.add_argument("--hold", type=float, default=300.0,
                   help="target hold time after dropout (ms)")
    p.add_argument("--report", type=float, default=1.0,
                   help="console report interval (s)")
    p.add_argument("--csv", help="write every point to this CSV file")
    p.add_argument("--summary", help="write run summary JSON to this file")
    p.add_argument("--plot", action="store_true", help="live polar plot")
    p.add_argument("--no-query", action="store_true",
                   help="do not query device info/health before starting")
    p.add_argument("--no-start", action="store_true",
                   help="do not send A5 60; use with --no-query for pure listen-only")
    p.add_argument("--list", action="store_true", help="list serial ports and exit")
    p.add_argument("--self-test", action="store_true", help="run parser tests and exit")
    return p.parse_args(argv)


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = parse_args(argv)
    if args.self_test:
        return self_test()
    if args.list:
        print_ports()
        return 0
    try:
        return run(args)
    except Exception as exc:
        print(f"ERROR: {exc}")
        return 2


if __name__ == "__main__":
    sys.exit(main())
