"""
Unified always-on pre-allocated lores frame ring buffer.
Serves three consumers from a single zero-allocation memory pool:
  1. Event video recorder pre-roll (get_recent_frames).
  2. Audit snapshot timestamp lookup (get_closest), replacing npu_lores_history.
  3. Visual home re-zero pre-move reference capture (get_last_stationary_home),
     with zero idle downscaling or grayscale conversion.
"""

from typing import List, Optional, Tuple

import numpy as np


class LoresFrameRing:
    """Fixed-capacity pre-allocated RGB/BGR lores frame ring with lightweight pose metadata."""

    def __init__(self, capacity: int, height: int, width: int, channels: int = 3):
        self._cap = max(2, int(capacity))
        self._pool = np.empty((self._cap, int(height), int(width), int(channels)), dtype=np.uint8)
        # Per-slot metadata: (capture_mono, pan_cap, tilt_cap, hw_moving, is_monochrome)
        self._meta: List[Optional[Tuple[float, int, int, bool, bool]]] = [None] * self._cap
        self._idx = 0
        self._count = 0

    @property
    def capacity(self) -> int:
        return self._cap

    def __len__(self) -> int:
        return self._count

    def clear(self):
        self._idx = 0
        self._count = 0
        for i in range(self._cap):
            self._meta[i] = None

    def push(
        self,
        frame_lores: np.ndarray,
        capture_mono: float,
        pan_cap: int,
        tilt_cap: int,
        hw_moving: bool,
        is_monochrome: bool,
    ):
        """Copies frame_lores into the next pre-allocated slot (zero heap allocations)."""
        np.copyto(self._pool[self._idx], frame_lores)
        self._meta[self._idx] = (
            float(capture_mono),
            int(pan_cap),
            int(tilt_cap),
            bool(hw_moving),
            bool(is_monochrome),
        )
        self._idx = (self._idx + 1) % self._cap
        if self._count < self._cap:
            self._count += 1

    def get_recent_frames(self, wanted: int) -> List[np.ndarray]:
        """Returns copies of up to `wanted` most recent frames in chronological order (oldest -> newest)."""
        n = min(max(0, int(wanted)), self._count)
        if n == 0:
            return []
        start = (self._idx - n) % self._cap
        return [self._pool[(start + i) % self._cap].copy() for i in range(n)]

    def get_closest(self, target_mono: float, max_delta_sec: float = 0.08) -> Optional[np.ndarray]:
        """Returns a copy of the frame whose capture_mono is closest to target_mono within max_delta_sec."""
        if self._count == 0:
            return None
        best_slot = -1
        best_delta = float("inf")
        start = (self._idx - self._count) % self._cap
        for i in range(self._count):
            slot = (start + i) % self._cap
            meta = self._meta[slot]
            if meta is None:
                continue
            delta = abs(meta[0] - float(target_mono))
            if delta < best_delta:
                best_delta = delta
                best_slot = slot
        if best_slot >= 0 and best_delta <= float(max_delta_sec):
            return self._pool[best_slot].copy()
        return None

    def get_last_stationary_home(
        self,
        home_tol_mrad: int = 3,
        max_age_sec: Optional[float] = 5.0,
        now_mono: Optional[float] = None,
    ) -> Optional[Tuple[float, np.ndarray, bool]]:
        """
        Walks backward from the newest slot to locate the most recent crisp,
        stationary (0, 0) frame. Prefers a frame at least 1 slot older than the
        newest capture to guarantee zero initial-acceleration blur, falling back
        to the newest slot if it is the only stationary home frame available.

        Returns (capture_mono, frame_copy, is_monochrome) or None.
        """
        if self._count == 0:
            return None
        fallback_slot = -1
        fallback_meta = None
        for back in range(self._count):
            slot = (self._idx - 1 - back) % self._cap
            meta = self._meta[slot]
            if meta is None:
                continue
            cap_mono, pan_cap, tilt_cap, hw_moving, is_mono = meta
            if max_age_sec is not None and now_mono is not None and (float(now_mono) - cap_mono) > float(max_age_sec):
                break
            if abs(pan_cap) <= home_tol_mrad and abs(tilt_cap) <= home_tol_mrad and (not hw_moving):
                if back >= 1:
                    return cap_mono, self._pool[slot].copy(), is_mono
                fallback_slot = slot
                fallback_meta = meta
        if fallback_slot >= 0 and fallback_meta is not None:
            return fallback_meta[0], self._pool[fallback_slot].copy(), fallback_meta[4]
        return None
