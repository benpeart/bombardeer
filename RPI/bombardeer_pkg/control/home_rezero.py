"""
Automatic Pre-Move Visual Home Re-Zeroing.
- Zero idle compute/memory overhead: reads the crisp pre-move frame directly
  from the unified LoresFrameRing at the exact moment the turret departs (0, 0)
  and converts/downscales that single frame once.
- When the turret returns to (0, 0) and settles, measures sub-pixel background
  shift across the full vertical scene (masking only the turret-mounted barrel
  on the right; no hardcoded porch-rail or site-specific crops).
- If drift exceeds VERIFY_TOLERANCE_MRAD (3.0 mrad / ~1.6 px) with high match
  confidence and within safety limits, nudges out the residual (up to 2 passes)
  and sends ESP32 'H' (HOME_ZERO) to lock physical home back to (0, 0).
- Retains the pre-move anchor across sub-threshold (1.5-3.0 mrad) returns while
  lighting remains stable to prevent cumulative random-walk drift over time.
- Immediately preempted by any live wildlife lock, OFF mode, or calibration.
"""

import logging
import math
import threading
from typing import Optional, Tuple

import cv2
import numpy as np

from bombardeer_pkg.config import BombardeerConfig

log = logging.getLogger("Bombardeer")


def _to_gray_640(frame: np.ndarray) -> np.ndarray:
    """Converts a 1280x720 (or other) BGR/RGB/gray frame into a 640x360 uint8 grayscale array."""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
    if gray.shape[0] != 360 or gray.shape[1] != 640:
        gray = cv2.resize(gray, (640, 360), interpolation=cv2.INTER_AREA)
    return gray


def measure_home_shift_mrad(
    ref_frame: np.ndarray,
    cur_frame: np.ndarray,
    focal_length_720: float = 540.4,
) -> Tuple[float, float, float, float, float]:
    """
    Measures the corrective (corr_pan_mrad, corr_tilt_mrad) needed to return the
    turret from cur_frame back to ref_frame, along with (corr_score, dx_720, dy_720).

    Masks ONLY the turret-mounted right-side barrel (x > 75%), because hardware
    rigidly attached to the turret never shifts in image space and would create
    a false (0, 0) correlation peak. Uses the full vertical frame (no site-specific
    porch-rail crop) so it works identically on porch mounts, tripods, or open yards.

    Inset slide margins (+/-100 px pan, +/-48 px tilt at 640x360) cover up to
    +/-354 mrad pan and +/-176 mrad tilt at 720p focal length 540.4 px.

    Sign convention (matching ballistics.py):
      - Turret drifted RIGHT (actual_pan < 0) -> scene shifts LEFT (dx_720 < 0)
        -> corr_pan_mrad = atan2(-dx_720, f) * 1000 > 0 (nudge LEFT to return to 0).
      - Turret drifted DOWN (actual_tilt < 0) -> scene shifts UP (dy_720 < 0)
        -> corr_tilt_mrad = atan2(-dy_720, f) * 1000 > 0 (nudge UP to return to 0).
    """
    ref = _to_gray_640(ref_frame)
    cur = _to_gray_640(cur_frame)
    h, w = ref.shape[:2]

    rx1, rx2 = 0, int(0.75 * w)
    ry1, ry2 = 0, h
    mx, my = 100, 48

    tpl = ref[ry1 + my : ry2 - my, rx1 + mx : rx2 - mx]
    search = cur[ry1:ry2, rx1:rx2]

    if float(tpl.std()) < 6.0 or float(search.std()) < 6.0:
        return 0.0, 0.0, 0.0, 0.0, 0.0

    res = cv2.matchTemplate(search, tpl, cv2.TM_CCOEFF_NORMED)
    _, max_val, _, (ix, iy) = cv2.minMaxLoc(res)

    sub_x, sub_y = float(ix), float(iy)
    if 0 < ix < res.shape[1] - 1:
        denom = float(res[iy, ix - 1]) - 2.0 * float(res[iy, ix]) + float(res[iy, ix + 1])
        if abs(denom) > 1e-6:
            sub_x += 0.5 * (float(res[iy, ix - 1]) - float(res[iy, ix + 1])) / denom
    if 0 < iy < res.shape[0] - 1:
        denom = float(res[iy - 1, ix]) - 2.0 * float(res[iy, ix]) + float(res[iy + 1, ix])
        if abs(denom) > 1e-6:
            sub_y += 0.5 * (float(res[iy - 1, ix]) - float(res[iy + 1, ix])) / denom

    dx_720 = (sub_x - float(mx)) * 2.0
    dy_720 = (sub_y - float(my)) * 2.0
    corr_pan_mrad = math.atan2(-dx_720, float(focal_length_720)) * 1000.0
    corr_tilt_mrad = math.atan2(-dy_720, float(focal_length_720)) * 1000.0
    return corr_pan_mrad, corr_tilt_mrad, float(max_val), dx_720, dy_720


class VisualHomeRezeroManager:
    """
    Thread-safe state machine driven from VisionMain (Core 0) that pulls the
    pre-move stationary frame directly from LoresFrameRing on departure and
    automatically verifies/re-zeros physical home after any return-to-home move.
    """

    HOME_POS_TOL_MRAD = 3
    DEPART_POS_MRAD = 5
    SETTLE_SEC = 0.40

    # Tight enough to prevent cumulative drift (~1.6 px), ~5x above sub-pixel noise
    VERIFY_TOLERANCE_MRAD = 3.0
    # Retain anchor if sub-threshold residual is 1.5-3.0 mrad so tiny slips cannot random-walk
    ANCHOR_RETENTION_MRAD = 1.5
    ANCHOR_MIN_CORR = 0.85
    ANCHOR_MAX_AGE_SEC = 600.0

    MIN_CORR = 0.65
    MAX_REF_AGE_SEC = 900.0
    MAX_CORR_PAN_MRAD = 350.0
    MAX_CORR_TILT_MRAD = 175.0
    MAX_CORRECTION_PASSES = 2
    MOVE_TIMEOUT_SEC = 4.5
    REZERO_TIMEOUT_SEC = 2.5

    def __init__(self, cfg: BombardeerConfig):
        self.cfg = cfg
        self._lock = threading.Lock()
        self._state = "IDLE"  # IDLE | AWAY | SETTLING | CORRECTING | REZEROING

        # Frozen pre-move reference for the current excursion (populated once on departure)
        self._frozen_ref: Optional[np.ndarray] = None
        self._frozen_mono = 0.0
        self._frozen_is_mono = False
        self._anchor_retained = False

        # Active verification / correction tracking
        self._settle_since_mono = 0.0
        self._cmd_sent_mono = 0.0
        self._target_pan = 0
        self._target_tilt = 0
        self._corr_passes = 0
        self._cum_corr_pan = 0.0
        self._cum_corr_tilt = 0.0

        # Telemetry / health stats
        self._total_verifications = 0
        self._total_corrections = 0
        self._last_corr_pan = 0.0
        self._last_corr_tilt = 0.0
        self._last_corr_score = 0.0
        self._last_result = "IDLE"

    def is_motion_owned(self) -> bool:
        """True only while actively nudging back to true home or waiting for ESP32 'H'."""
        with self._lock:
            return self._state in ("CORRECTING", "REZEROING")

    def invalidate_reference(self, reason: str = ""):
        """Clears frozen reference (e.g., on camera sensor switch or serial disconnect)."""
        with self._lock:
            self._frozen_ref = None
            self._anchor_retained = False
            if self._state in ("SETTLING", "CORRECTING", "REZEROING"):
                self._state = "IDLE"
        if reason:
            log.debug(f"[HOME-REZERO] Reference invalidated ({reason}).")

    def get_status_dict(self) -> dict:
        with self._lock:
            return {
                "state": self._state,
                "has_reference": self._frozen_ref is not None,
                "anchor_retained": self._anchor_retained,
                "total_verifications": self._total_verifications,
                "total_corrections": self._total_corrections,
                "last_corr_pan_mrad": round(self._last_corr_pan, 1),
                "last_corr_tilt_mrad": round(self._last_corr_tilt, 1),
                "last_corr_score": round(self._last_corr_score, 3),
                "last_result": self._last_result,
            }

    def _abort_active_unlocked(self, reason: str, new_state: str = "IDLE"):
        if self._state in ("SETTLING", "CORRECTING", "REZEROING"):
            log.info(f"[HOME-REZERO] Preempted/aborted ({reason}); yielding control.")
            self._last_result = f"ABORTED:{reason}"
            self._state = new_state
            self._settle_since_mono = 0.0
            self._corr_passes = 0

    def _freeze_from_ring(self, lores_ring, mono_now: float) -> bool:
        """
        Pulls the last stationary (0, 0) frame from LoresFrameRing and converts it
        once to 640x360 grayscale. Returns True if a valid frozen reference is ready.
        """
        with self._lock:
            if self._anchor_retained and self._frozen_ref is not None:
                return True

        if lores_ring is None:
            return False

        entry = lores_ring.get_last_stationary_home(
            home_tol_mrad=self.HOME_POS_TOL_MRAD,
            max_age_sec=5.0,
            now_mono=mono_now,
        )
        if entry is None:
            return False

        ref_ts, ref_frame, ref_is_mono = entry
        ref_gray = _to_gray_640(ref_frame)
        with self._lock:
            self._frozen_ref = ref_gray
            self._frozen_mono = ref_ts
            self._frozen_is_mono = ref_is_mono
        return True

    def step(
        self,
        frame_lores: np.ndarray,
        capture_mono: float,
        pan_cap: int,
        tilt_cap: int,
        cur_pan: int,
        cur_tilt: int,
        hw_moving: bool,
        mode: str,
        is_monochrome: bool,
        has_target: bool,
        cal_owned: bool,
        state,
        mono_now: float,
        lores_ring=None,
    ):
        """Advances the visual home re-zero state machine on each camera frame."""
        if not state.is_serial_connected():
            self.invalidate_reference("serial_disconnected")
            return

        at_home_live = (abs(cur_pan) <= self.HOME_POS_TOL_MRAD) and (abs(cur_tilt) <= self.HOME_POS_TOL_MRAD)
        departed = (
            abs(cur_pan) > self.DEPART_POS_MRAD
            or abs(cur_tilt) > self.DEPART_POS_MRAD
            or hw_moving
        )

        # Safety invariant: OFF / SAFE never commands turret motion; live target or calibration always preempts.
        if mode == "OFF" or cal_owned:
            with self._lock:
                self._abort_active_unlocked("mode_off" if mode == "OFF" else "cal_owned", new_state="IDLE")
                if mode == "OFF":
                    # Operator may manually move/re-zero in OFF; drop old anchor so next ON starts fresh
                    self._frozen_ref = None
                    self._anchor_retained = False
            return

        if has_target:
            with self._lock:
                cur_st = self._state
            if cur_st == "IDLE":
                if self._freeze_from_ring(lores_ring, mono_now):
                    with self._lock:
                        self._state = "AWAY"
            elif cur_st in ("SETTLING", "CORRECTING", "REZEROING"):
                with self._lock:
                    self._abort_active_unlocked("target_acquired", new_state="AWAY")
            return

        with self._lock:
            cur_state = self._state

        # --- STATE 1: IDLE at home (0, 0) — zero per-frame image processing ---
        if cur_state == "IDLE":
            if departed:
                if self._freeze_from_ring(lores_ring, mono_now):
                    with self._lock:
                        self._state = "AWAY"
                        age_ms = max(0.0, mono_now - self._frozen_mono) * 1000.0
                        retained = self._anchor_retained
                    log.debug(
                        f"[HOME-REZERO] Departed home; froze pre-move reference "
                        f"(age={age_ms:.0f}ms, retained={retained})."
                    )
                return

            if at_home_live and (not hw_moving):
                with self._lock:
                    if self._anchor_retained and (
                        (self._frozen_is_mono != is_monochrome)
                        or ((mono_now - self._frozen_mono) > self.ANCHOR_MAX_AGE_SEC)
                    ):
                        self._anchor_retained = False
                        self._frozen_ref = None
            return

        # --- STATE 2: AWAY (turret is out on an engagement/move) ---
        if cur_state == "AWAY":
            if at_home_live and (not hw_moving):
                with self._lock:
                    self._state = "SETTLING"
                    self._settle_since_mono = mono_now
                    self._corr_passes = 0
                    self._cum_corr_pan = 0.0
                    self._cum_corr_tilt = 0.0
            return

        # --- STATE 3: SETTLING at (0, 0) -> VERIFY ---
        if cur_state == "SETTLING":
            if (not at_home_live) or hw_moving:
                with self._lock:
                    self._state = "AWAY"
                return
            if (mono_now - self._settle_since_mono) < self.SETTLE_SEC:
                return

            with self._lock:
                ref_img = self._frozen_ref
                ref_mono = self._frozen_mono
                ref_is_mono = self._frozen_is_mono

            if ref_img is None:
                with self._lock:
                    self._state = "IDLE"
                return

            age_sec = mono_now - ref_mono
            if (age_sec > self.MAX_REF_AGE_SEC) or (ref_is_mono != is_monochrome):
                reason = "mode_changed" if ref_is_mono != is_monochrome else f"ref_aged({age_sec:.0f}s)"
                log.info(f"[HOME-REZERO] Skipping verification ({reason}).")
                with self._lock:
                    self._frozen_ref = None
                    self._anchor_retained = False
                    self._last_result = f"SKIPPED:{reason}"
                    self._state = "IDLE"
                return

            self._evaluate_and_act(
                ref_img=ref_img,
                frame_lores=frame_lores,
                cur_pan=cur_pan,
                cur_tilt=cur_tilt,
                state=state,
                mono_now=mono_now,
                is_post_nudge=False,
            )
            return

        # --- STATE 4: CORRECTING (waiting for corrective nudge to finish & settle) ---
        if cur_state == "CORRECTING":
            with self._lock:
                tgt_p = self._target_pan
                tgt_t = self._target_tilt
                cmd_mono = self._cmd_sent_mono
                settle_since = self._settle_since_mono

            at_target = (abs(cur_pan - tgt_p) <= 2) and (abs(cur_tilt - tgt_t) <= 2) and (not hw_moving)
            timed_out = (mono_now - cmd_mono) > self.MOVE_TIMEOUT_SEC

            if at_target:
                if settle_since <= 0.0:
                    with self._lock:
                        self._settle_since_mono = mono_now
                    return
                if (mono_now - settle_since) < self.SETTLE_SEC:
                    return
            elif not timed_out:
                return
            else:
                log.warning(
                    f"[HOME-REZERO] Corrective nudge timed out at ({cur_pan:+d},{cur_tilt:+d}) "
                    f"targeting ({tgt_p:+d},{tgt_t:+d}); aborting re-zero."
                )
                with self._lock:
                    self._frozen_ref = None
                    self._anchor_retained = False
                    self._last_result = "TIMEOUT_MOVE"
                    self._state = "IDLE"
                return

            with self._lock:
                ref_img = self._frozen_ref
            if ref_img is None:
                with self._lock:
                    self._state = "IDLE"
                return

            self._evaluate_and_act(
                ref_img=ref_img,
                frame_lores=frame_lores,
                cur_pan=cur_pan,
                cur_tilt=cur_tilt,
                state=state,
                mono_now=mono_now,
                is_post_nudge=True,
            )
            return

        # --- STATE 5: REZEROING (waiting for ESP32 'H' to report (0, 0)) ---
        if cur_state == "REZEROING":
            with self._lock:
                cmd_mono = self._cmd_sent_mono
                cum_p = self._cum_corr_pan
                cum_t = self._cum_corr_tilt

            if at_home_live and (not hw_moving):
                msg = f"HOME RE-ZEROED: dPan {cum_p:+.1f} mrad, dTilt {cum_t:+.1f} mrad"
                log.warning(f"[HOME-REZERO] {msg}")
                state.set_alert(msg, duration=4.5)
                with self._lock:
                    self._total_corrections += 1
                    self._last_result = "REZEROED"
                    self._frozen_ref = None
                    self._anchor_retained = False
                    self._state = "IDLE"
            elif (mono_now - cmd_mono) > self.REZERO_TIMEOUT_SEC:
                log.warning(f"[HOME-REZERO] Timed out waiting for ESP32 'H' zero confirmation at ({cur_pan:+d},{cur_tilt:+d}).")
                with self._lock:
                    self._last_result = "TIMEOUT_REZERO"
                    self._frozen_ref = None
                    self._anchor_retained = False
                    self._state = "IDLE"

    def _evaluate_and_act(
        self,
        ref_img: np.ndarray,
        frame_lores: np.ndarray,
        cur_pan: int,
        cur_tilt: int,
        state,
        mono_now: float,
        is_post_nudge: bool,
    ):
        corr_pan, corr_tilt, score, _, _ = measure_home_shift_mrad(
            ref_img, frame_lores, focal_length_720=self.cfg.optics.focal_length_px
        )
        max_axis_err = max(abs(corr_pan), abs(corr_tilt))

        with self._lock:
            self._total_verifications += 1
            self._last_corr_pan = corr_pan
            self._last_corr_tilt = corr_tilt
            self._last_corr_score = score
            passes = self._corr_passes
            ref_age = mono_now - self._frozen_mono

        if score < self.MIN_CORR:
            log.warning(
                f"[HOME-REZERO] Low match confidence (corr={score:.2f} < {self.MIN_CORR:.2f}); "
                f"skipping correction."
            )
            with self._lock:
                self._last_result = f"LOW_CONF({score:.2f})"
                self._frozen_ref = None
                self._anchor_retained = False
                self._state = "IDLE"
            return

        if abs(corr_pan) > self.MAX_CORR_PAN_MRAD or abs(corr_tilt) > self.MAX_CORR_TILT_MRAD:
            msg = (
                f"HOME DRIFT OUT OF BOUNDS: ({corr_pan:+.0f},{corr_tilt:+.0f}) mrad "
                f"(corr={score:.2f}); manual re-zero needed"
            )
            log.warning(f"[HOME-REZERO] {msg}")
            state.set_alert(msg, duration=6.0)
            with self._lock:
                self._last_result = "OUT_OF_BOUNDS"
                self._frozen_ref = None
                self._anchor_retained = False
                self._state = "IDLE"
            return

        # Within tolerance!
        if max_axis_err <= self.VERIFY_TOLERANCE_MRAD:
            if is_post_nudge:
                state.command_bus.request_home_zero()
                with self._lock:
                    self._state = "REZEROING"
                    self._cmd_sent_mono = mono_now
                return

            retain = (
                max_axis_err >= self.ANCHOR_RETENTION_MRAD
                and score >= self.ANCHOR_MIN_CORR
                and ref_age <= self.ANCHOR_MAX_AGE_SEC
            )
            log.info(
                f"[HOME-REZERO] Home verified OK: err=({corr_pan:+.1f},{corr_tilt:+.1f}) mrad "
                f"(corr={score:.2f}, retain_anchor={retain})."
            )
            with self._lock:
                self._last_result = "OK"
                self._anchor_retained = retain
                if not retain:
                    self._frozen_ref = None
                self._state = "IDLE"
            return

        # Residual exceeds tolerance -> nudge if passes remain, else accept post-nudge & send 'H'
        if passes >= self.MAX_CORRECTION_PASSES:
            log.warning(
                f"[HOME-REZERO] Residual ({corr_pan:+.1f},{corr_tilt:+.1f}) mrad after {passes} passes; "
                f"locking best position with 'H'."
            )
            state.command_bus.request_home_zero()
            with self._lock:
                self._state = "REZEROING"
                self._cmd_sent_mono = mono_now
            return

        ctrl = self.cfg.control
        new_pan = max(ctrl.pan_min_mrad, min(ctrl.pan_max_mrad, int(round(cur_pan + corr_pan))))
        new_tilt = max(ctrl.tilt_min_mrad, min(ctrl.tilt_max_mrad, int(round(cur_tilt + corr_tilt))))
        log.info(
            f"[HOME-REZERO] Pass {passes + 1}/{self.MAX_CORRECTION_PASSES}: drift=({corr_pan:+.1f},{corr_tilt:+.1f}) mrad "
            f"(corr={score:.2f}) -> nudging to P({new_pan:+d},{new_tilt:+d})."
        )
        state.command_bus.request_setpoint(new_pan, new_tilt)
        with self._lock:
            self._state = "CORRECTING"
            self._target_pan = new_pan
            self._target_tilt = new_tilt
            self._cmd_sent_mono = mono_now
            self._settle_since_mono = 0.0
            self._corr_passes += 1
            self._cum_corr_pan += corr_pan
            self._cum_corr_tilt += corr_tilt
