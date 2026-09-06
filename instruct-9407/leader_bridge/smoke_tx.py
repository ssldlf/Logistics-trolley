#!/usr/bin/env python3
"""无 ROS：往从机发一包 LEADER_STATE，测 UDP 是否通。"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from packet import LeaderState, pack_leader_state  # noqa: E402
from transport import UdpTransport  # noqa: E402


def main() -> None:
    dest = sys.argv[1] if len(sys.argv) > 1 else "10.1.1.117"
    port = int(sys.argv[2]) if len(sys.argv) > 2 else 25100
    tr = UdpTransport(bind="0.0.0.0", bind_port=0, dests=[(dest, port)])
    try:
        st = LeaderState(src_id=0, seq=99, t_ms=1, vx=0.42, omega_z=0.0, yaw=0.0)
        tr.send(pack_leader_state(st))
    finally:
        tr.close()
    print(f"TX_OK dest={dest}:{port}")


if __name__ == "__main__":
    main()
