#!/usr/bin/env python3
"""从机互撞：UWB 对端距离过近则停车。

只看从机（忽略头机 ID）。Tracer Mini 手册车宽 416 mm，默认停在 1.5 倍车宽。
EMA + 连帧确认 + 滞回，减轻 LinkTrack 噪声导致的来回停。
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, Iterable, Optional, Tuple


# AgileX Tracer Mini 手册：427.5 × 416 × 194 mm
TRACER_MINI_WIDTH_M = 0.416


@dataclass
class PeerStopConfig:
    body_width_m: float = TRACER_MINI_WIDTH_M
    stop_mult: float = 1.5
    clear_margin_m: float = 0.15
    ema_alpha: float = 0.3
    enter_n: int = 5
    exit_n: int = 10
    min_r: float = 0.15
    max_r: float = 8.0
    jump_m: float = 1.0
    leader_id: int = 0
    peer_ids: Tuple[int, ...] = ()
    stale_s: float = 0.5


@dataclass
class PeerStopStatus:
    blocked: bool
    reason_id: Optional[int]
    d_raw: Optional[float]
    d_filt: Optional[float]
    stop_m: float
    clear_m: float


@dataclass
class _Track:
    ema: float
    last_t: float
    below_n: int = 0
    above_n: int = 0


class PeerStop:
    def __init__(self, cfg: PeerStopConfig | None = None) -> None:
        self.cfg = cfg or PeerStopConfig()
        self._tracks: Dict[int, _Track] = {}
        self._blocked = False
        self._reason_id: Optional[int] = None

    @property
    def stop_m(self) -> float:
        return float(self.cfg.body_width_m) * float(self.cfg.stop_mult)

    @property
    def clear_m(self) -> float:
        return self.stop_m + float(self.cfg.clear_margin_m)

    def reset(self) -> None:
        self._tracks.clear()
        self._blocked = False
        self._reason_id = None

    def _wanted(self, node_id: int) -> bool:
        if int(node_id) == int(self.cfg.leader_id):
            return False
        if self.cfg.peer_ids:
            return int(node_id) in self.cfg.peer_ids
        return True

    def update(
        self,
        nodes: Iterable[Tuple[int, float]],
        now: float,
    ) -> PeerStopStatus:
        g = self.cfg
        seen: set[int] = set()
        closest_id: Optional[int] = None
        closest_raw: Optional[float] = None
        closest_filt: Optional[float] = None

        for nid, dist in nodes:
            nid = int(nid)
            if not self._wanted(nid):
                continue
            d = float(dist)
            if d < g.min_r or d > g.max_r or d != d:
                continue
            seen.add(nid)
            tr = self._tracks.get(nid)
            if tr is not None and abs(d - tr.ema) > g.jump_m:
                tr.last_t = now
                continue
            if tr is None:
                tr = _Track(ema=d, last_t=now)
                self._tracks[nid] = tr
            else:
                tr.ema = (1.0 - g.ema_alpha) * tr.ema + g.ema_alpha * d
                tr.last_t = now
            if tr.ema < self.stop_m:
                tr.below_n += 1
                tr.above_n = 0
            elif tr.ema > self.clear_m:
                tr.above_n += 1
                tr.below_n = 0
            else:
                tr.below_n = 0
                tr.above_n = 0
            if closest_filt is None or tr.ema < closest_filt:
                closest_id = nid
                closest_raw = d
                closest_filt = tr.ema

        for nid, tr in list(self._tracks.items()):
            if nid not in seen and (now - tr.last_t) > g.stale_s:
                del self._tracks[nid]

        enter = any(t.below_n >= g.enter_n for t in self._tracks.values())
        fully_clear = (not self._tracks) or all(
            t.above_n >= g.exit_n for t in self._tracks.values()
        )

        if not self._blocked and enter:
            self._blocked = True
            self._reason_id = closest_id
        elif self._blocked and fully_clear:
            self._blocked = False
            self._reason_id = None
        elif self._blocked and self._reason_id not in self._tracks:
            danger = [(nid, t) for nid, t in self._tracks.items() if t.ema < self.clear_m]
            if danger:
                danger.sort(key=lambda it: it[1].ema)
                self._reason_id = danger[0][0]

        return PeerStopStatus(
            blocked=self._blocked,
            reason_id=self._reason_id,
            d_raw=closest_raw,
            d_filt=None if closest_filt is None else round(closest_filt, 4),
            stop_m=self.stop_m,
            clear_m=self.clear_m,
        )
