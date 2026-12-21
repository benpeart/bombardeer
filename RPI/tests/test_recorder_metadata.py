"""Recorder clips must be phone-playable H.264 with correct creation_time metadata and file mtime."""

import datetime
import json
import os
import shutil
import subprocess

import numpy as np
import pytest

from bombardeer_pkg.hardware.recorder import FfmpegH264Writer, stamp_clip_mtime, utc_creation_time

pytestmark = pytest.mark.skipif(not (shutil.which("ffmpeg") and shutil.which("ffprobe")), reason="ffmpeg/ffprobe required")

EST = datetime.timezone(datetime.timedelta(hours=-5))


def test_utc_creation_time_converts_local_to_utc():
    assert utc_creation_time(datetime.datetime(2026, 12, 20, 17, 42, 45, tzinfo=EST)) == "2026-12-20T22:42:45Z"


def test_clip_is_phone_playable_and_stamped(tmp_path):
    start = datetime.datetime(2026, 12, 20, 17, 42, 45, tzinfo=EST)
    path = str(tmp_path / "clip.mp4")
    w = FfmpegH264Writer(path, 15.0, (320, 240), start)
    assert w.isOpened()
    for i in range(15):
        w.write(np.full((240, 320, 3), i * 10, dtype=np.uint8))
    w.release()
    stamp_clip_mtime(path, start)

    out = subprocess.run(
        ["ffprobe", "-v", "error", "-show_entries", "format_tags=creation_time:stream=codec_name,pix_fmt:stream_tags=creation_time",
         "-of", "json", path], capture_output=True, text=True, check=True).stdout
    info = json.loads(out)
    st = info["streams"][0]
    assert st["codec_name"] == "h264" and st["pix_fmt"] == "yuv420p"
    assert info["format"]["tags"]["creation_time"].startswith("2026-12-20T22:42:45")
    assert st["tags"]["creation_time"].startswith("2026-12-20T22:42:45")
    assert os.path.getmtime(path) == pytest.approx(start.timestamp(), abs=1)
    # faststart: moov atom precedes mdat
    data = open(path, "rb").read()
    assert data.find(b"moov") < data.find(b"mdat")
