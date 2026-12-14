#!/usr/bin/env python3
"""ROS 2 DDS P2P Swarm Communication Benchmark (SaVi-MPC realistic traffic).

Runs inside the `solo` container on each Pi using the active Fast DDS profile
(FASTRTPS_DEFAULT_PROFILES_FILE) and ROS_DOMAIN_ID.

Simulates the exact per-UAV broadcast streams from the 3-UAV swarm proposal:
  - state  (20 Hz, ~160 B):  pose + velocity (BEST_EFFORT, KEEP_LAST(1))
  - plan   (10 Hz, ~2400 B): nominal + backup trajectories H=20, Hb=25 (BEST_EFFORT, KEEP_LAST(1))
  - target (10 Hz, ~200 B):  AprilTag target observation (BEST_EFFORT, KEEP_LAST(1))

Also runs a lightweight 10 Hz echo-pong to measure clock-independent RTT/2
alongside Chrony-synchronized one-way latency (t_recv - t_send).
"""
import argparse
import json
import math
import struct
import time
from collections import defaultdict

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from std_msgs.msg import UInt8MultiArray


QOS_BEST_EFFORT = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    durability=DurabilityPolicy.VOLATILE,
)

# Header: magic (4B), seq (Q=8B), t_send_ns (Q=8B) -> 20 bytes
HDR_FMT = "<4sQQ"
HDR_SIZE = struct.calcsize(HDR_FMT)


def make_payload(magic: bytes, seq: int, total_bytes: int) -> list:
    t_ns = time.time_ns()
    pad_len = max(0, total_bytes - HDR_SIZE)
    buf = struct.pack(HDR_FMT, magic, seq, t_ns) + (b"\x5a" * pad_len)
    return list(buf)


def parse_header(data) -> tuple:
    raw = bytes(data[:HDR_SIZE])
    return struct.unpack(HDR_FMT, raw)


def pct(vals, p):
    if not vals:
        return None
    s = sorted(vals)
    idx = min(len(s) - 1, int(len(s) * p))
    return s[idx]


class SwarmBenchNode(Node):
    def __init__(self, pub_names, sub_names, duration_s, warmup_s, state_hz, plan_hz, target_hz, plan_bytes, echo_peer):
        super().__init__(f"bench_p2p_{pub_names[0]}")
        self.pub_names = pub_names
        self.sub_names = sub_names
        self.duration_s = duration_s
        self.warmup_s = warmup_s
        self.plan_bytes = plan_bytes
        self.t_start = time.monotonic()
        self.t_record = self.t_start + warmup_s
        self.t_end = self.t_record + duration_s

        # Publishers per local (or virtual) UAV name
        self.pubs = {}
        self.seqs = defaultdict(int)
        for name in pub_names:
            self.pubs[(name, "state")] = self.create_publisher(UInt8MultiArray, f"/{name}/bench/state", QOS_BEST_EFFORT)
            self.pubs[(name, "plan")] = self.create_publisher(UInt8MultiArray, f"/{name}/bench/plan", QOS_BEST_EFFORT)
            self.pubs[(name, "target")] = self.create_publisher(UInt8MultiArray, f"/{name}/bench/target", QOS_BEST_EFFORT)

        # Stats per (peer, stream)
        self.stats = {}
        self.subs = []
        for peer in sub_names:
            for stream in ("state", "plan", "target"):
                key = (peer, stream)
                self.stats[key] = {
                    "one_way_ms": [],
                    "inter_arrival_ms": [],
                    "last_recv_mono": None,
                    "first_seq": None,
                    "last_seq": None,
                    "rx_count": 0,
                    "out_of_order": 0,
                    "bytes": 0,
                }
                sub = self.create_subscription(
                    UInt8MultiArray,
                    f"/{peer}/bench/{stream}",
                    lambda msg, k=key: self._on_stream(k, msg),
                    QOS_BEST_EFFORT,
                )
                self.subs.append(sub)

        # Echo ping/pong for clock-independent RTT
        self.my_name = pub_names[0]
        self.echo_peer = echo_peer
        self.rtt_ms = []
        self.ping_seq = 0
        self.pub_pong = self.create_publisher(UInt8MultiArray, f"/{self.my_name}/bench/pong", QOS_BEST_EFFORT)
        self.sub_ping = self.create_subscription(
            UInt8MultiArray,
            f"/{echo_peer}/bench/ping",
            self._on_ping,
            QOS_BEST_EFFORT,
        )
        self.pub_ping = self.create_publisher(UInt8MultiArray, f"/{self.my_name}/bench/ping", QOS_BEST_EFFORT)
        self.sub_pong = self.create_subscription(
            UInt8MultiArray,
            f"/{echo_peer}/bench/pong",
            self._on_pong,
            QOS_BEST_EFFORT,
        )

        # Timers
        self.create_timer(1.0 / state_hz, self._pub_state)
        self.create_timer(1.0 / plan_hz, self._pub_plan)
        self.create_timer(1.0 / target_hz, self._pub_target)
        self.create_timer(0.1, self._pub_ping)

    def _pub_stream(self, stream: str, magic: bytes, nbytes: int):
        for name in self.pub_names:
            k = (name, stream)
            self.seqs[k] += 1
            msg = UInt8MultiArray()
            msg.data = make_payload(magic, self.seqs[k], nbytes)
            self.pubs[k].publish(msg)

    def _pub_state(self):
        self._pub_stream("state", b"STAT", 160)

    def _pub_plan(self):
        self._pub_stream("plan", b"PLAN", self.plan_bytes)

    def _pub_target(self):
        self._pub_stream("target", b"TARG", 200)

    def _pub_ping(self):
        self.ping_seq += 1
        msg = UInt8MultiArray()
        msg.data = make_payload(b"PING", self.ping_seq, 64)
        self.pub_ping.publish(msg)

    def _on_ping(self, msg: UInt8MultiArray):
        # Immediately echo back unchanged payload (keeps original sender timestamp)
        self.pub_pong.publish(msg)

    def _on_pong(self, msg: UInt8MultiArray):
        now_mono = time.monotonic()
        if now_mono < self.t_record or now_mono > self.t_end:
            return
        now_ns = time.time_ns()
        _, _, t_send_ns = parse_header(msg.data)
        self.rtt_ms.append((now_ns - t_send_ns) / 1e6)

    def _on_stream(self, key, msg: UInt8MultiArray):
        now_mono = time.monotonic()
        if now_mono < self.t_record or now_mono > self.t_end:
            return
        now_ns = time.time_ns()
        _, seq, t_send_ns = parse_header(msg.data)
        st = self.stats[key]
        st["one_way_ms"].append((now_ns - t_send_ns) / 1e6)
        if st["last_recv_mono"] is not None:
            st["inter_arrival_ms"].append((now_mono - st["last_recv_mono"]) * 1000.0)
        st["last_recv_mono"] = now_mono
        if st["first_seq"] is None:
            st["first_seq"] = seq
        if st["last_seq"] is not None and seq <= st["last_seq"]:
            st["out_of_order"] += 1
        st["last_seq"] = seq
        st["rx_count"] += 1
        st["bytes"] += len(msg.data)

    def summary(self):
        out = {
            "pub_names": self.pub_names,
            "sub_names": self.sub_names,
            "duration_s": self.duration_s,
            "streams": {},
            "rtt": {},
        }
        for (peer, stream), st in self.stats.items():
            rx = st["rx_count"]
            expected = (st["last_seq"] - st["first_seq"] + 1) if (rx > 0 and st["first_seq"] is not None) else 0
            loss_pct = (100.0 * (expected - rx) / expected) if expected > 0 else 100.0
            ow = st["one_way_ms"]
            ia = st["inter_arrival_ms"]
            jitter = (
                math.sqrt(sum((x - sum(ow) / len(ow)) ** 2 for x in ow) / len(ow))
                if len(ow) > 1
                else 0.0
            )
            out["streams"][f"{peer}/{stream}"] = {
                "rx": rx,
                "expected": expected,
                "loss_pct": round(loss_pct, 2),
                "ooo": st["out_of_order"],
                "kbps": round((st["bytes"] * 8.0) / (self.duration_s * 1000.0), 1),
                "ow_p50_ms": round(pct(ow, 0.50), 2) if ow else None,
                "ow_p95_ms": round(pct(ow, 0.95), 2) if ow else None,
                "ow_p99_ms": round(pct(ow, 0.99), 2) if ow else None,
                "ow_max_ms": round(max(ow), 2) if ow else None,
                "ow_jitter_ms": round(jitter, 2),
                "ia_p95_ms": round(pct(ia, 0.95), 2) if ia else None,
                "ia_max_ms": round(max(ia), 2) if ia else None,
            }
        if self.rtt_ms:
            r = self.rtt_ms
            out["rtt"] = {
                "samples": len(r),
                "rtt_p50_ms": round(pct(r, 0.50), 2),
                "rtt_p95_ms": round(pct(r, 0.95), 2),
                "rtt_p99_ms": round(pct(r, 0.99), 2),
                "rtt_max_ms": round(max(r), 2),
                "one_way_est_p50_ms": round(pct(r, 0.50) / 2.0, 2),
                "one_way_est_p95_ms": round(pct(r, 0.95) / 2.0, 2),
            }
        return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pub", required=True, help="Comma-separated local/virtual UAV names to publish")
    ap.add_argument("--sub", required=True, help="Comma-separated peer UAV names to subscribe")
    ap.add_argument("--echo-peer", required=True, help="Peer UAV name for ping/pong RTT")
    ap.add_argument("--duration", type=float, default=30.0)
    ap.add_argument("--warmup", type=float, default=3.0)
    ap.add_argument("--state-hz", type=float, default=20.0)
    ap.add_argument("--plan-hz", type=float, default=10.0)
    ap.add_argument("--target-hz", type=float, default=10.0)
    ap.add_argument("--plan-bytes", type=int, default=2400)
    args = ap.parse_args()

    rclpy.init()
    node = SwarmBenchNode(
        pub_names=[x.strip() for x in args.pub.split(",") if x.strip()],
        sub_names=[x.strip() for x in args.sub.split(",") if x.strip()],
        duration_s=args.duration,
        warmup_s=args.warmup,
        state_hz=args.state_hz,
        plan_hz=args.plan_hz,
        target_hz=args.target_hz,
        plan_bytes=args.plan_bytes,
        echo_peer=args.echo_peer.strip(),
    )
    try:
        while rclpy.ok() and time.monotonic() < node.t_end:
            rclpy.spin_once(node, timeout_sec=0.01)
    finally:
        print(json.dumps(node.summary(), indent=2))
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
