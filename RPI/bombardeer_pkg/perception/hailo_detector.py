"""
Process-isolated Hailo-8 wildlife detector with spawn IPC, exact minimal-ROI
planning, strict single-in-flight freshness, per-job capture metadata, supervisor
auto-restart, and ground-plane/horizon safety vetoes.
"""

import atexit
from collections import deque
import logging
import multiprocessing as mp
import os
import threading
import time
import traceback
from multiprocessing import shared_memory

import numpy as np

from bombardeer_pkg.config import BombardeerConfig
from bombardeer_pkg.control.ballistics import compute_target_kinematics, evaluate_ground_plane
from bombardeer_pkg.perception.base import BaseTargetDetector, TrackingPolicy, wildlife_tracking_policy
from bombardeer_pkg.perception.hailo_worker import hailo_worker_main
from bombardeer_pkg.perception.tiling import build_pass_plan, compute_plan_roi_bounds
from bombardeer_pkg.state import SystemState
from bombardeer_pkg.utils import RateLimitedLogger

log = logging.getLogger("Bombardeer")

try:
    import hailo_platform  # noqa: F401
    HAILO_AVAILABLE = True
except ImportError:
    HAILO_AVAILABLE = False


class HailoWildlifeDetector(BaseTargetDetector):
    """Manages spawned HailoNPUProc, minimal ROI transfer, and bounded restart supervision."""

    RESTART_BACKOFF_BASE_SEC = 2.0
    _lores_ring = None  # Class default so __new__-based test stubs safely resolve None

    def __init__(self, cfg: BombardeerConfig, state: SystemState):
        self.cfg = cfg
        self.state = state
        self._lock = threading.Lock()
        self._rate_log = RateLimitedLogger(interval_sec=5.0)

        self._latest_detections = []
        self._latest_debug_info = {"veto_boxes": [], "rejected_animals": []}
        self._latest_capture_mono = 0.0
        self._npu_latency_ms = 0.0
        self._npu_fps = 0.0
        self._npu_scan_mode = "IDLE"
        self._active = False
        self._track_miss_streak = 0

        self._proc = None
        self._shm = None
        self._req_tx = None
        self._ack_rx = None
        self._res_rx = None
        self._avail_flag = None
        self._stop_flag = None
        self._shm_busy = False
        self._in_flight_jobs = 0
        self._pending_jobs = deque(maxlen=8)  # (capture_mono, is_monochrome)
        self._min_valid_capture_mono = 0.0
        self._shm_sent_mono = 0.0
        self._restart_count = 0
        self._next_restart_mono = 0.0
        self._lores_ring = None

        self.model_path = self._find_model()
        if not HAILO_AVAILABLE or not self.model_path:
            log.warning("[HAILO] HailoRT or MDV6-yolov9-c-1280.hef unavailable.")
            return

        max_bytes = cfg.camera.max_sensor_width * cfg.camera.max_sensor_height * 3
        self._shm = shared_memory.SharedMemory(create=True, size=max_bytes)
        self._spawn_worker()
        atexit.register(self.shutdown)

    def _find_model(self):
        candidates = [
            os.path.join(self.cfg.base_dir, "MDV6-yolov9-c-1280.hef"),
            os.path.join(self.cfg.base_dir, "models", "MDV6-yolov9-c-1280.hef"),
            "/home/ben/bombardeer/MDV6-yolov9-c-1280.hef",
            "/home/ben/bombardeer/models/MDV6-yolov9-c-1280.hef",
            "/home/ben/Bombardeer/MDV6-yolov9-c-1280.hef",
            "/home/ben/Bombardeer/models/MDV6-yolov9-c-1280.hef",
        ]
        return next((p for p in candidates if os.path.exists(p)), None)

    def _spawn_worker(self):
        ctx = mp.get_context("spawn")
        req_rx, self._req_tx = ctx.Pipe(duplex=False)
        self._ack_rx, ack_tx = ctx.Pipe(duplex=False)
        self._res_rx, res_tx = ctx.Pipe(duplex=False)
        self._avail_flag = ctx.Value("i", 0, lock=False)
        self._stop_flag = ctx.Value("i", 0, lock=False)
        self._shm_busy = False
        self._in_flight_jobs = 0
        self._pending_jobs.clear()

        self._proc = ctx.Process(
            target=hailo_worker_main,
            args=(
                self.model_path,
                self._shm.name,
                req_rx,
                ack_tx,
                res_tx,
                self._avail_flag,
                self._stop_flag,
                self.cfg.camera,
                self.cfg.optics,
                self.cfg.wildlife,
            ),
            daemon=True,
            name="HailoNPUProcess",
        )
        self._proc.start()

    def _cleanup_worker(self):
        try:
            if self._stop_flag is not None:
                self._stop_flag.value = 1
            if self._req_tx is not None:
                try:
                    self._req_tx.send(None)
                except Exception:
                    pass
            if self._proc is not None and self._proc.is_alive():
                self._proc.join(timeout=1.0)
                if self._proc.is_alive():
                    self._proc.terminate()
                    self._proc.join(timeout=0.5)
        except Exception as exc:
            log.warning(f"[HAILO] Worker cleanup warning: {exc}")
        self._proc = None
        self._shm_busy = False
        self._in_flight_jobs = 0
        self._pending_jobs.clear()

    def shutdown(self):
        self._cleanup_worker()
        if self._shm is not None:
            try:
                self._shm.close()
                self._shm.unlink()
            except Exception:
                pass
            self._shm = None

    def check_supervisor(self):
        """Restarts HailoNPUProc on crash or >5s stall (SHM copy OR NPU inference); disarms live fire."""
        if self._shm is None or self._proc is None:
            return
        now = time.monotonic()
        stalled = (self._shm_busy or self._in_flight_jobs > 0) and ((now - self._shm_sent_mono) > 5.0)
        dead = not self._proc.is_alive()
        if not dead and not stalled:
            return
        if now < self._next_restart_mono:
            return

        reason = "stalled >5s" if stalled else f"exited rc={self._proc.exitcode}"
        log.error(f"[HAILO SUPERVISOR] Worker {reason}! Disarming and scheduling restart.")
        self.state.update_health(hailo_available=False, npu_fps=0.0, npu_scan_mode="FAULT")
        self.state.set_alert("HAILO NPU FAULT - RESTARTING", duration=4.0)

        mode, _ = self.state.get_turret_mode()
        if mode in ("ARMED", "CALIBRATE"):
            self.state.set_turret_mode("ON")
            self.state.command_bus.request_trigger(0)

        self._min_valid_capture_mono = now
        self._cleanup_worker()
        if self._restart_count < self.cfg.wildlife.max_npu_restarts:
            self._restart_count += 1
            self.state.inc_health("npu_restarts", 1)
            delay = self.RESTART_BACKOFF_BASE_SEC * (2 ** (self._restart_count - 1))
            self._next_restart_mono = now + min(30.0, delay)
            try:
                self._spawn_worker()
            except Exception as exc:
                log.error(f"[HAILO SUPERVISOR] Restart #{self._restart_count} failed: {exc}")
        else:
            self.state.set_alert("HAILO NPU PERMANENT FAULT", duration=10.0)
            self._next_restart_mono = now + 60.0

    @property
    def name(self) -> str:
        return "WILDLIFE"

    @property
    def uses_native_roi(self) -> bool:
        return True

    @property
    def prefers_high_res_day_sensor(self) -> bool:
        return True

    @property
    def saves_acquire_audit_snapshot(self) -> bool:
        return True

    def get_tracking_policy(self, cfg, mode: str, npu_lat_sec: float = 0.0) -> TrackingPolicy:
        return wildlife_tracking_policy(cfg, mode, npu_lat_sec)

    def get_kinematics(self, range_m: float, optics):
        return compute_target_kinematics(range_m, optics)

    def get_association_gate(self, prim_rng: float, dt_eff: float, optics, ctrl):
        kin = compute_target_kinematics(prim_rng, optics)
        mpp = max(0.5, float(optics.mrad_per_pixel))
        kin_gate_x = ((kin.max_v_pan_mrad_s * dt_eff) + kin.max_step_margin_pan_mrad) / mpp
        kin_gate_y = ((kin.max_v_tilt_mrad_s * dt_eff) + kin.max_step_margin_tilt_mrad) / mpp
        gx = max(float(ctrl.confirmation_max_jump_px), min(220.0, kin_gate_x))
        gy = max(45.0, min(110.0, kin_gate_y))
        max_range_delta_m = (kin.max_radial_speed_m_s * dt_eff) + max(1.6, 0.15 * float(prim_rng))
        return gx, gy, max_range_delta_m

    def format_hud_telemetry(self, cam_tag: str, health: dict) -> str:
        return f"{cam_tag} {health['npu_scan_mode']}:{health['npu_fps']:.1f}Hz({health['npu_latency_ms']:.0f}ms)"

    def format_standby_telemetry(self) -> str:
        tel = self.get_telemetry()
        return f" | NPU:{tel.get('npu_fps', 0.0):4.1f}Hz({tel.get('npu_latency_ms', 0.0):3.0f}ms {tel.get('scan_mode', 'IDLE')})"

    @property
    def is_available(self) -> bool:
        ok = (
            self._avail_flag is not None
            and self._proc is not None
            and self._proc.is_alive()
            and self._avail_flag.value == 1
        )
        self.state.update_health(hailo_available=ok)
        return ok

    def _poll_ack(self):
        while self._ack_rx is not None and self._ack_rx.poll():
            try:
                self._ack_rx.recv()
                self._shm_busy = False
            except (EOFError, OSError):
                break

    def is_idle(self) -> bool:
        """True only when no SHM transfer or NPU inference job is currently in flight."""
        if not self.is_available:
            return True
        self._poll_ack()
        self._drain_results()
        return (not self._shm_busy) and (self._in_flight_jobs == 0)

    def is_ready_for_frame(self) -> bool:
        """
        Enforces strict single-in-flight job discipline so frames never sit stale in
        the IPC pipe for ~280 ms waiting behind an active 350 ms SCAN-12MP pass.
        """
        if not self.is_available:
            return False
        self._poll_ack()
        self._drain_results()
        return (not self._shm_busy) and (self._in_flight_jobs == 0)

    def discard_older_than(self, cutoff_mono: float):
        """Fences off any in-flight NPU job captured before a sensor/detector switch."""
        self._min_valid_capture_mono = max(self._min_valid_capture_mono, float(cutoff_mono))
        self._track_miss_streak = 0
        with self._lock:
            self._latest_detections = []
            self._latest_debug_info = {"veto_boxes": [], "rejected_animals": []}
            self._latest_capture_mono = 0.0

    def set_lores_ring(self, lores_ring):
        """Attaches the unified LoresFrameRing for appearance-verified static trunk filtering."""
        self._lores_ring = lores_ring

    def set_active(self, active: bool):
        self._active = active
        if not active:
            self.discard_older_than(time.monotonic())
            with self._lock:
                self._npu_fps = 0.0
                self._npu_scan_mode = "IDLE"
            self.state.update_health(npu_fps=0.0, npu_scan_mode="IDLE")

    def get_telemetry(self) -> dict:
        with self._lock:
            return {
                "npu_fps": self._npu_fps,
                "npu_latency_ms": self._npu_latency_ms,
                "scan_mode": self._npu_scan_mode,
                "available": self.is_available,
            }

    def get_last_debug_info(self) -> dict:
        with self._lock:
            return {
                "veto_boxes": list(self._latest_debug_info.get("veto_boxes", [])),
                "rejected_animals": list(self._latest_debug_info.get("rejected_animals", [])),
            }

    def prepare_plan(self, sensor_w: int, sensor_h: int, tilt_mrad: float, track_box, pan_mrad: float = 0.0):
        """
        Builds the exact multi-tile or tracking-crop plan and its minimal enclosing
        native ROI rectangle so VisionMain copies only required sensor pixels.
        """
        track_active = track_box is not None
        if not track_active:
            self._track_miss_streak = 0
        force_scan = track_active and (self._track_miss_streak >= 2)
        mode_tag, pass_plan = build_pass_plan(
            sensor_w=sensor_w,
            sensor_h=sensor_h,
            tilt_mrad=tilt_mrad,
            track_active=track_active,
            track_box=track_box,
            cam=self.cfg.camera,
            optics=self.state.site_calibration.get_tiling_optics(self.cfg.optics, pan_mrad),
            wl=self.cfg.wildlife,
            force_scan=force_scan,
        )
        roi_bounds = compute_plan_roi_bounds(pass_plan)
        return mode_tag, pass_plan, roi_bounds, track_active, force_scan

    def _pop_job_is_monochrome(self, eff_mono: float, fallback_is_mono: bool) -> bool:
        """Retrieves the exact ISP monochrome state recorded when eff_mono was submitted."""
        while self._pending_jobs:
            ts, mono_flag = self._pending_jobs[0]
            if ts < (eff_mono - 0.02):
                self._pending_jobs.popleft()
                continue
            if abs(ts - eff_mono) <= 0.02:
                self._pending_jobs.popleft()
                return mono_flag
            break
        return fallback_is_mono

    def _drain_results(self, fallback_is_monochrome: bool = False):
        if self._res_rx is None:
            return
        while self._res_rx.poll():
            try:
                (
                    dets,
                    debug_info,
                    eff_mono,
                    dt_ms,
                    cur_fps,
                    scan_mode_tag,
                    was_tracking,
                    was_force_scan,
                ) = self._res_rx.recv()
            except (EOFError, OSError) as exc:
                self._rate_log.error("pipe_recv", f"[HAILO] Pipe recv error: {exc}")
                break
            except Exception as exc:
                self._rate_log.error("decode_err", f"[HAILO] Result error: {exc}\n{traceback.format_exc()}")
                break

            self._in_flight_jobs = max(0, self._in_flight_jobs - 1)
            job_is_mono = self._pop_job_is_monochrome(eff_mono, fallback_is_monochrome)

            # Discard stale results from before a sensor/detector switch or supervisor restart
            if (not self._active) or (eff_mono < self._min_valid_capture_mono):
                continue

            pan_at_cap, tilt_at_cap = self.state.get_turret_pos_at_time(eff_mono)
            veto_boxes = debug_info.get("veto_boxes", [])
            deferred_animals = debug_info.pop("veto_deferred_animals", [])
            if veto_boxes:
                lores_ring = getattr(self, "_lores_ring", None)
                frame_lores = (
                    lores_ring.get_closest(eff_mono, max_delta_sec=0.12)
                    if lores_ring is not None
                    else None
                )
                active_vetoes, suppressed_trunks = self.state.site_calibration.filter_static_trunk_vetoes(
                    veto_boxes=veto_boxes,
                    frame_lores=frame_lores,
                    pan_at_cap=pan_at_cap,
                    tilt_at_cap=tilt_at_cap,
                    is_monochrome=job_is_mono,
                )
                debug_info["veto_boxes"] = active_vetoes
                if suppressed_trunks:
                    debug_info.setdefault("suppressed_trunks", []).extend(suppressed_trunks)
                if not active_vetoes and suppressed_trunks:
                    # Every veto box was an appearance-verified static tree trunk -> restore animal candidates
                    if deferred_animals and not dets:
                        dets = deferred_animals
                    debug_info["rejected_animals"] = [
                        r for r in debug_info.get("rejected_animals", [])
                        if not str(r.get("reason", "")).startswith("SCENE_VETO:")
                    ]
                veto_boxes = active_vetoes

            if veto_boxes:
                if dets:
                    top_veto = max(veto_boxes, key=lambda v: float(v.get("score", 0.0)))
                    veto_cls = top_veto.get("class", "VETO")
                    veto_score = float(top_veto.get("score", 0.0))
                    rejected = debug_info.setdefault("rejected_animals", [])
                    for d in dets:
                        pa, pp, pv = d.get("probs", (d["score"], 0.0, 0.0))
                        rejected.append({
                            "reason": f"SCENE_VETO:{veto_cls}({veto_score:.2f})",
                            "box": d["box"],
                            "probs": (pa, pp, pv),
                        })
                    dets = []
            elif dets:
                metric_optics, yard_top_mrad, roll_mrad, use_ground_range = (
                    self.state.site_calibration.get_ground_plane_params(self.cfg.optics, pan_at_cap)
                )
                get_prof = getattr(self.state.site_calibration, "get_yard_top_profile_copy", None)
                yard_top_profile = get_prof() if callable(get_prof) else None
                rejected = debug_info.setdefault("rejected_animals", [])
                filtered = []
                for d in dets:
                    pa, pp, pv = d.get("probs", (d["score"], 0.0, 0.0))
                    if job_is_mono and d["score"] < self.cfg.wildlife.monochrome_conf_thresh:
                        rejected.append({"reason": f"MONO_CONF({d['score']:.2f})", "box": d["box"], "probs": (pa, pp, pv)})
                        continue

                    raw_stadia_m = d.get("range_m", metric_optics.default_fallback_range_m)
                    ok, rej_reason, fused_range = evaluate_ground_plane(
                        box_xyxy=d["box"],
                        tilt_at_cap=tilt_at_cap,
                        stadia_range_m=raw_stadia_m,
                        max_animal_height_m=self.cfg.wildlife.max_animal_height_m,
                        cam=self.cfg.camera,
                        optics=metric_optics,
                        roll_mrad=roll_mrad,
                        yard_top_mrad=yard_top_mrad,
                        use_ground_range=use_ground_range,
                        yard_top_profile=yard_top_profile,
                        pan_at_cap=pan_at_cap,
                    )
                    if not ok:
                        rejected.append({"reason": rej_reason, "box": d["box"], "probs": (pa, pp, pv)})
                        continue
                    d["range_m"] = fused_range
                    filtered.append(d)
                    self.state.site_calibration.observe_passive_wildlife(
                        d["box"], tilt_at_cap, raw_stadia_m, eff_mono
                    )
                dets = filtered

            if was_tracking:
                if dets or was_force_scan:
                    self._track_miss_streak = 0
                else:
                    self._track_miss_streak += 1

            with self._lock:
                self._latest_detections = dets
                self._latest_debug_info = debug_info
                self._latest_capture_mono = eff_mono
                self._npu_latency_ms = dt_ms
                self._npu_fps = cur_fps
                self._npu_scan_mode = scan_mode_tag
            self.state.update_health(npu_fps=cur_fps, npu_latency_ms=dt_ms, npu_scan_mode=scan_mode_tag)
            self._restart_count = 0

    def detect(
        self,
        frame_roi: np.ndarray,
        capture_mono_time: float,
        is_monochrome: bool = False,
        tilt_mrad: float = 0.0,
        track_box=None,
        sensor_size=None,
        plan_bundle=None,
    ):
        self.check_supervisor()
        if not self.is_available:
            return [], 0.0

        self._drain_results(fallback_is_monochrome=is_monochrome)

        if frame_roi is not None and self.is_ready_for_frame():
            roi_h, roi_w = frame_roi.shape[:2]
            full_w, full_h = sensor_size if sensor_size is not None else (roi_w, roi_h)
            if plan_bundle is None:
                plan_bundle = self.prepare_plan(full_w, full_h, tilt_mrad, track_box)
            mode_tag, pass_plan, (roi_x0, roi_y0, exp_w, exp_h), was_tracking, was_force_scan = plan_bundle

            if roi_w == exp_w and roi_h == exp_h and (roi_w * roi_h * 3) <= self._shm.size:
                shm_view = np.ndarray((roi_h, roi_w, 3), dtype=np.uint8, buffer=self._shm.buf)
                np.copyto(shm_view, frame_roi)
                try:
                    self._req_tx.send((
                        float(capture_mono_time),
                        int(full_w),
                        int(full_h),
                        int(roi_x0),
                        int(roi_y0),
                        int(roi_w),
                        int(roi_h),
                        mode_tag,
                        pass_plan,
                        was_tracking,
                        was_force_scan,
                    ))
                    self._shm_busy = True
                    self._in_flight_jobs += 1
                    self._pending_jobs.append((float(capture_mono_time), bool(is_monochrome)))
                    self._shm_sent_mono = time.monotonic()
                except (BrokenPipeError, OSError) as exc:
                    self._rate_log.error("pipe_send", f"[HAILO] Submit error: {exc}")

        with self._lock:
            dets = list(self._latest_detections)
            eff_mono = self._latest_capture_mono
        return dets, eff_mono
