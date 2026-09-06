#!/usr/bin/env python3
"""无 ROS：在本机 :25100 听一包，确认对端 UDP 能到。"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from packet import unpack_leader_state  # noqa: E402
from transport import UdpTransport  # noqa: E402


def main() -> None:
    port = int(sys.argv[1]) if len(sys.argv) > 1 else 25100
    timeout = float(sys.argv[2]) if len(sys.argv) > 2 else 8.0
    tr = UdpTransport(bind="0.0.0.0", bind_port=port, dests=[])
    try:
        pkt = tr.recv(timeout)
    finally:
        tr.close()
    if pkt is None:
        print("RX_NONE")
        raise SystemExit(1)
    st = unpack_leader_state(pkt)
    print(f"RX_OK seq={st.seq} vx={st.vx:.3f} src={st.src_id}")


if __name__ == "__main__":
    main()
