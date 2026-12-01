#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""End-to-end test of lidar_tool.py with a fake serial port (no hardware)."""

import json
import os
import tempfile

import lidar_tool as lt


class FakeSerial:
    def __init__(self):
        self.rx = bytearray()
        self.tx = bytearray()
        self.closed = False

    @property
    def in_waiting(self):
        return len(self.rx)

    def read(self, n=1):
        n = max(1, min(int(n), len(self.rx)))
        data = bytes(self.rx[:n])
        del self.rx[:n]
        return data

    def write(self, data):
        self.tx.extend(data)
        if data == lt.CMD_INFO:
            content = bytes([151, 0x0D, 0x01, 0x01]) + bytes(range(16))
            self.rx.extend(
                bytes([0xA5, 0x5A]) + len(content).to_bytes(4, "little")
                + bytes([0x04]) + content
            )
        elif data == lt.CMD_HEALTH:
            content = bytes([0x00, 0x00, 0x00])
            self.rx.extend(
                bytes([0xA5, 0x5A]) + len(content).to_bytes(4, "little")
                + bytes([0x06]) + content
            )
        elif data == lt.CMD_START:
            self.rx.extend(make_stream())
        return len(data)

    def flush(self):
        pass

    def reset_input_buffer(self):
        self.rx.clear()

    def reset_output_buffer(self):
        pass

    def close(self):
        self.closed = True


def make_stream():
    out = bytearray()
    for _ in range(5):
        out += lt.build_packet(0x21, [(0.0, 3.0, 100, 0)])
        for a0 in range(1, 360, 20):
            count = min(20, 360 - a0)
            pts = []
            for i in range(count):
                a = a0 + i
                human = (a <= 10 or a >= 350)
                pts.append((float(a), 3.0 if human else 6.0, 100, 0))
            out += lt.build_packet(0x20, pts)
    return bytes(out)


def main():
    fake = FakeSerial()
    lt.open_port = lambda name, baud: fake  # type: ignore

    tmp = tempfile.mkdtemp(prefix="lidar_e2e_")
    csv_path = os.path.join(tmp, "points.csv")
    json_path = os.path.join(tmp, "summary.json")

    args = lt.parse_args([
        "--port", "COM_TEST",
        "--duration", "0.6",
        "--report", "0.2",
        "--csv", csv_path,
        "--summary", json_path,
    ])
    rc = lt.run(args)
    assert rc == 0, f"run() returned {rc}"
    assert os.path.getsize(csv_path) > 100, "CSV is empty"
    with open(json_path, encoding="utf-8") as f:
        payload = json.load(f)
    assert payload["packets_ok"] > 0, payload
    last = payload["last_result"]
    assert last is not None, payload
    assert last["target_valid"], last
    assert abs(last["target_distance_m"] - 3.0) < 0.15, last
    assert abs(last["target_angle_deg"]) < 2.0, last
    print("E2E TEST PASSED")
    print(json.dumps({
        "packets_ok": payload["packets_ok"],
        "packets_bad": payload["packets_bad"],
        "scans": payload["scans"],
        "target": [last["target_distance_m"], last["target_angle_deg"]],
    }, indent=2))


if __name__ == "__main__":
    main()
