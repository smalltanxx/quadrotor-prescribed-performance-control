#!/usr/bin/env python3
"""Minimal MAVLink GCS heartbeat for PX4 SITL arming health check.
This script deliberately avoids mavutil (the local pymavlink install has a
mismatched dialect); it packs a v2 HEARTBEAT with the dialect module directly.
All control/telemetry still use uXRCE-DDS.
"""
import socket, time, argparse
from pymavlink.dialects.v20 import common

def build_heartbeat():
    mav = common.MAVLink(None)
    mav.srcSystem = 255       # GCS system id
    mav.srcComponent = 190    # GCS component id
    msg = mav.heartbeat_encode(
        common.MAV_TYPE_GCS,
        common.MAV_AUTOPILOT_INVALID,
        0, 0,
        common.MAV_STATE_ACTIVE)
    return bytearray(msg.pack(mav))

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bind', default='127.0.0.1')
    ap.add_argument('--local-port', type=int, default=14550)
    ap.add_argument('--target', default='127.0.0.1')
    ap.add_argument('--target-port', type=int, default=18570)
    ap.add_argument('--rate', type=float, default=2.0)
    a = ap.parse_args()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind((a.bind, a.local_port))
    buf = build_heartbeat()
    print(f"sending GCS heartbeat {a.bind}:{a.local_port} -> {a.target}:{a.target_port} "
          f"({len(buf)} bytes, {a.rate} Hz)", flush=True)
    seq = 0
    while True:
        # increment MAVLink sequence field (byte 4) so receivers accept it
        buf[4] = seq % 256
        # recompute checksum is required when seq changes? no: checksum covers header including seq.
        # Use the dialect encoder each time to keep the checksum valid.
        sock.sendto(build_heartbeat(), (a.target, a.target_port))
        seq += 1
        time.sleep(1.0 / a.rate)

if __name__ == '__main__':
    main()
