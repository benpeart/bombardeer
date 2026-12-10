"""Core-1 asynchronous 1280x720 lores event video recorder and storage headroom manager."""

import datetime
import glob
import logging
import os
import queue
import shutil
import subprocess

import cv2

from bombardeer_pkg.config import BombardeerConfig
from bombardeer_pkg.state import SystemState
from bombardeer_pkg.utils import set_os_thread_name

log = logging.getLogger("Bombardeer")


class FfmpegH264Writer:
    """cv2.VideoWriter-compatible H.264 writer: pipes raw BGR frames to an ffmpeg libx264 process.

    Produces browser-playable H.264/yuv420p MP4. The Pi 5 has no hardware H.264 encoder, but
    libx264 ultrafast at 720p fits comfortably on one core (ffmpeg inherits the recorder
    thread's core-1 affinity).
    """

    def __init__(self, path: str, fps: float, size: tuple):
        self._proc = None
        self._w, self._h = size
        exe = shutil.which("ffmpeg")
        if not exe:
            return
        cmd = [
            exe, "-hide_banner", "-loglevel", "error", "-y",
            "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", f"{self._w}x{self._h}", "-r", f"{fps:.3f}", "-i", "-",
            "-an", "-c:v", "libx264", "-preset", "ultrafast", "-crf", "18", "-pix_fmt", "yuv420p",
            "-movflags", "+faststart", path,
        ]
        try:
            self._proc = subprocess.Popen(cmd, stdin=subprocess.PIPE)
        except Exception as exc:
            log.debug(f"[RECORDER] ffmpeg launch failed: {exc}")
            self._proc = None

    def isOpened(self) -> bool:
        return self._proc is not None and self._proc.poll() is None

    def write(self, frame):
        if not self.isOpened():
            raise RuntimeError("ffmpeg process is not running")
        if frame.shape[1] != self._w or frame.shape[0] != self._h:
            frame = cv2.resize(frame, (self._w, self._h))
        self._proc.stdin.write(frame.tobytes())

    def release(self):
        if self._proc is None:
            return
        try:
            self._proc.stdin.close()
            self._proc.wait(timeout=30)
        except Exception as exc:
            log.error(f"[RECORDER] ffmpeg finalize error: {exc}")
            self._proc.kill()
        self._proc = None


def ensure_storage_headroom(cfg: BombardeerConfig, state: SystemState):
    st = cfg.storage
    try:
        _, _, free = shutil.disk_usage(cfg.recordings_dir)
        free_gb = free / (1024 ** 3)
        state.update_health(free_disk_gb=free_gb)

        if free_gb < st.min_free_space_gb:
            state.set_alert(f"LOW STORAGE: {free_gb:.1f} GB Free", duration=4.0)

        files = glob.glob(os.path.join(cfg.recordings_dir, "wildlife_*.*"))
        if not files:
            return
        files.sort(key=os.path.getmtime)
        archive_gb = sum(os.path.getsize(f) for f in files) / (1024 ** 3)

        for fpath in files:
            if free_gb >= st.min_free_space_gb and archive_gb <= st.max_recordings_storage_gb:
                break
            sz = os.path.getsize(fpath)
            try:
                os.remove(fpath)
                log.info(f"[STORAGE] Purged old recording: {fpath}")
                archive_gb -= sz / (1024 ** 3)
                _, _, free = shutil.disk_usage(cfg.recordings_dir)
                free_gb = free / (1024 ** 3)
                state.update_health(free_disk_gb=free_gb)
            except OSError as exc:
                log.error(f"[STORAGE] Purge failed on {fpath}: {exc}")
    except Exception as exc:
        log.error(f"[STORAGE] Disk check failed: {exc}")


def video_recorder_worker(cfg: BombardeerConfig, state: SystemState, record_queue: queue.Queue):
    writer = None
    recording_active = False
    current_filepath = None
    frames_written = 0

    # Browser-playable H.264 via ffmpeg/libx264 first. OpenCV's own avc1 is omitted: on the Pi 5 it
    # resolves to the nonexistent h264_v4l2m2m hardware encoder. The remaining codecs are last-resort
    # fallbacks that most browsers cannot play.
    codecs = (
        ("h264-ffmpeg", None, ".mp4"),
        ("mp4v", cv2.VideoWriter_fourcc(*"mp4v"), ".mp4"),
        ("MJPG", cv2.VideoWriter_fourcc(*"MJPG"), ".avi"),
    )

    set_os_thread_name("VidRecorder", cpu_cores=[1])

    def _finalize():
        nonlocal writer, recording_active, current_filepath, frames_written
        if not recording_active:
            return
        recording_active = False
        state.update_health(recorder_active=False)
        if writer is not None:
            try:
                writer.release()
                writer = None
                if current_filepath and os.path.exists(current_filepath):
                    kb = os.path.getsize(current_filepath) / 1024.0
                    log.info(f"[RECORDER] Finalized {current_filepath} ({frames_written} frames, {kb:.1f} KB)")
                    state.set_alert(f"Saved: {os.path.basename(current_filepath)}", duration=3.0)
            except Exception as exc:
                log.error(f"[RECORDER] Release error: {exc}")
        ensure_storage_headroom(cfg, state)

    while not state.shutdown_event.is_set():
        try:
            item = record_queue.get(timeout=0.3)
        except queue.Empty:
            continue

        cmd = item.get("cmd")
        if cmd == "start" and not recording_active:
            ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
            writer = None
            frames_written = 0
            current_filepath = None
            clip_fps = float(item.get("fps", cfg.camera.target_fps))

            for tag, fourcc, ext in codecs:
                cand_path = os.path.join(cfg.recordings_dir, f"wildlife_{ts}{ext}")
                try:
                    size = (cfg.camera.frame_width, cfg.camera.frame_height)
                    if fourcc is None:
                        cand = FfmpegH264Writer(cand_path, clip_fps, size)
                    else:
                        cand = cv2.VideoWriter(cand_path, fourcc, clip_fps, size)
                    if cand is not None and cand.isOpened():
                        writer = cand
                        current_filepath = cand_path
                        log.info(f"[RECORDER] Opened ({clip_fps:.1f} FPS, '{tag}') -> {current_filepath}")
                        if tag != "h264-ffmpeg":
                            log.warning(f"[RECORDER] H.264 unavailable (is ffmpeg installed?); using '{tag}', which browsers may not play")
                        break
                    if cand is not None:
                        cand.release()
                except Exception as exc:
                    log.debug(f"[RECORDER] Codec {tag} rejected: {exc}")

            if writer is not None and writer.isOpened():
                recording_active = True
                state.update_health(recorder_active=True, recorder_error=None)
                for f in item.get("pre_roll", []):
                    try:
                        writer.write(f)
                        frames_written += 1
                    except Exception as exc:
                        log.error(f"[RECORDER] Pre-roll write error: {exc}")
            else:
                state.update_health(recorder_active=False, recorder_error="All VideoWriter codecs failed")
                state.set_alert("RECORDER FAILED: Check Codecs", duration=5.0)

        elif cmd == "frame" and recording_active:
            frame = item.get("frame")
            if writer is not None and writer.isOpened() and frame is not None:
                try:
                    writer.write(frame)
                    frames_written += 1
                except Exception as exc:
                    log.error(f"[RECORDER] Frame write fault: {exc}")
                    state.update_health(recorder_error=str(exc))

        elif cmd == "stop":
            _finalize()

    _finalize()
    log.info("[RECORDER] VidRecorder shut down cleanly.")