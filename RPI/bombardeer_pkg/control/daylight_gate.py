"""
Encapsulated solar-elevation safety gate for Night-Only Armed Standby.

Design invariants:
  - Uses pure-Python NOAA solar elevation equations (UTC-based, DST-proof, zero
    external dependencies) so seasonal sunset/sunrise shifts are tracked automatically.
  - Location resolution precedence:
      1. Explicit `daylight.latitude` & `daylight.longitude` in config.yaml (CONFIG).
      2. Persisted `site_location.json` cache from a previous lookup (CACHED).
      3. Non-blocking background IP geolocation (`AUTO_IP`), persisted on success.
  - Fail-safe: when enabled, any unsynced clock (year < MIN_VALID_YEAR) or
    unresolved coordinates deny live fire (ARMED stays in NIGHT SCHEDULE standby).
  - Read path (`is_live_fire_allowed()`) is thread-safe and caches evaluations for
    15 seconds so the 50 Hz MotionServo loop incurs negligible overhead.
"""

from dataclasses import asdict, dataclass
from datetime import datetime, timedelta, timezone
import json
import logging
import math
import os
import threading
import time
from typing import Callable, Optional, Tuple
import urllib.request

from bombardeer_pkg.config import BombardeerConfig

log = logging.getLogger("Bombardeer")

MIN_VALID_YEAR = 2026
CACHE_TTL_SEC = 15.0
IP_RETRY_BASE_SEC = 30.0
IP_RETRY_MAX_SEC = 600.0


@dataclass(frozen=True)
class DaylightGateStatus:
    """Immutable snapshot of the daylight safety gate state."""

    enabled: bool
    live_fire_allowed: bool
    daylight_standby: bool
    sun_elevation_deg: Optional[float]
    max_sun_elevation_deg: float
    latitude: Optional[float]
    longitude: Optional[float]
    location_source: str  # "CONFIG" | "CACHED" | "AUTO_IP" | "UNRESOLVED"
    location_label: Optional[str]
    reason: str  # "DISABLED" | "NIGHT_ACTIVE" | "DAYLIGHT_LOCKOUT" | "LOCATION_UNKNOWN" | "CLOCK_UNSYNCED"
    next_transition_unix: Optional[float]


def compute_solar_elevation_deg(utc_dt: datetime, lat_deg: float, lon_deg: float) -> float:
    """
    Computes apparent solar elevation angle (degrees above horizon) for UTC time
    and WGS-84 (lat_deg, lon_deg) using the NOAA solar position equations.
    Accurate to ~0.05 deg; purely standard-library math and DST-independent.
    """
    if utc_dt.tzinfo is None:
        utc_dt = utc_dt.replace(tzinfo=timezone.utc)
    else:
        utc_dt = utc_dt.astimezone(timezone.utc)

    # Julian Day from Unix epoch (1970-01-01T00:00:00Z = JD 2440587.5)
    jd = (utc_dt.timestamp() / 86400.0) + 2440587.5
    t_cent = (jd - 2451545.0) / 36525.0

    # Geometric mean longitude & anomaly of the sun (degrees)
    l0 = (280.46646 + t_cent * (36000.76983 + 0.0003032 * t_cent)) % 360.0
    m_deg = 357.52911 + t_cent * (35999.05029 - 0.0001537 * t_cent)
    m_rad = math.radians(m_deg)
    ecc = 0.016708634 - t_cent * (0.000042037 + 0.0000001267 * t_cent)

    # Sun equation of center -> true longitude -> apparent longitude
    eq_center = (
        math.sin(m_rad) * (1.914602 - t_cent * (0.004817 + 0.000014 * t_cent))
        + math.sin(2.0 * m_rad) * (0.019993 - 0.000101 * t_cent)
        + math.sin(3.0 * m_rad) * 0.000289
    )
    true_long = l0 + eq_center
    omega = 125.04 - 1934.136 * t_cent
    app_long_rad = math.radians(true_long - 0.00569 - 0.00478 * math.sin(math.radians(omega)))

    # Mean and corrected obliquity of the ecliptic
    mean_obliq = 23.0 + (26.0 + (21.448 - t_cent * (46.815 + t_cent * (0.00059 - t_cent * 0.001813))) / 60.0) / 60.0
    obliq_corr_rad = math.radians(mean_obliq + 0.00256 * math.cos(math.radians(omega)))

    # Solar declination
    sin_decl = math.sin(obliq_corr_rad) * math.sin(app_long_rad)
    decl_rad = math.asin(max(-1.0, min(1.0, sin_decl)))

    # Equation of time (minutes)
    y = math.tan(obliq_corr_rad / 2.0) ** 2
    l0_rad = math.radians(l0)
    eq_time_min = 4.0 * math.degrees(
        y * math.sin(2.0 * l0_rad)
        - 2.0 * ecc * math.sin(m_rad)
        + 4.0 * ecc * y * math.sin(m_rad) * math.cos(2.0 * l0_rad)
        - 0.5 * y * y * math.sin(4.0 * l0_rad)
        - 1.25 * ecc * ecc * math.sin(2.0 * m_rad)
    )

    # True solar time & hour angle
    utc_minutes = utc_dt.hour * 60.0 + utc_dt.minute + (utc_dt.second + utc_dt.microsecond * 1e-6) / 60.0
    true_solar_min = (utc_minutes + eq_time_min + 4.0 * float(lon_deg)) % 1440.0
    hour_angle_deg = (true_solar_min / 4.0) - 180.0
    if hour_angle_deg < -180.0:
        hour_angle_deg += 360.0
    ha_rad = math.radians(hour_angle_deg)

    lat_rad = math.radians(float(lat_deg))
    cos_zenith = (
        math.sin(lat_rad) * math.sin(decl_rad)
        + math.cos(lat_rad) * math.cos(decl_rad) * math.cos(ha_rad)
    )
    zenith_deg = math.degrees(math.acos(max(-1.0, min(1.0, cos_zenith))))
    elev_deg = 90.0 - zenith_deg

    # Atmospheric refraction correction near/above horizon
    if elev_deg > -0.575:
        if elev_deg > 85.0:
            refrac_deg = 0.0
        else:
            te = math.tan(math.radians(elev_deg))
            if elev_deg > 5.0:
                refrac_arcsec = 58.1 / te - 0.07 / (te ** 3) + 0.000086 / (te ** 5)
            else:
                refrac_arcsec = 1735.0 + elev_deg * (-518.2 + elev_deg * (103.4 + elev_deg * (-12.79 + elev_deg * 0.711)))
            refrac_deg = refrac_arcsec / 3600.0
        elev_deg += refrac_deg

    return float(elev_deg)


def estimate_next_transition_unix(
    utc_dt: datetime,
    lat_deg: float,
    lon_deg: float,
    threshold_deg: float,
) -> Optional[float]:
    """
    Finds the next UTC Unix timestamp within 24 hours when solar elevation crosses
    threshold_deg (10-minute coarse scan + 8-step bisection -> ~2.3 s precision).
    """
    if utc_dt.tzinfo is None:
        utc_dt = utc_dt.replace(tzinfo=timezone.utc)
    else:
        utc_dt = utc_dt.astimezone(timezone.utc)

    step_sec = 600.0
    prev_t = utc_dt
    prev_above = compute_solar_elevation_deg(prev_t, lat_deg, lon_deg) > threshold_deg

    for k in range(1, 145):
        cur_t = utc_dt + timedelta(seconds=k * step_sec)
        cur_above = compute_solar_elevation_deg(cur_t, lat_deg, lon_deg) > threshold_deg
        if cur_above != prev_above:
            lo = prev_t.timestamp()
            hi = cur_t.timestamp()
            for _ in range(8):
                mid = 0.5 * (lo + hi)
                mid_dt = datetime.fromtimestamp(mid, tz=timezone.utc)
                mid_above = compute_solar_elevation_deg(mid_dt, lat_deg, lon_deg) > threshold_deg
                if mid_above == prev_above:
                    lo = mid
                else:
                    hi = mid
            return round(0.5 * (lo + hi), 1)
        prev_t = cur_t
        prev_above = cur_above
    return None


def _default_ip_geolocate(timeout_sec: float = 3.0) -> Optional[Tuple[float, float, Optional[str]]]:
    """
    Queries public IP geolocation endpoints (no API key required) to infer the
    turret's approximate latitude/longitude. Returns (lat, lon, label) or None.
    """
    providers = (
        ("http://ip-api.com/json/?fields=status,lat,lon,city,regionName", "ip-api"),
        ("https://ipinfo.io/json", "ipinfo"),
    )
    for url, kind in providers:
        try:
            req = urllib.request.Request(url, headers={"User-Agent": "Bombardeer/1.0"})
            with urllib.request.urlopen(req, timeout=timeout_sec) as resp:
                if resp.status != 200:
                    continue
                payload = json.loads(resp.read().decode("utf-8", errors="replace"))
            if kind == "ip-api" and payload.get("status") == "success":
                lat = float(payload["lat"])
                lon = float(payload["lon"])
                city = payload.get("city") or ""
                region = payload.get("regionName") or ""
                label = ", ".join(p for p in (city, region) if p) or None
                if -90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0:
                    return lat, lon, label
            elif kind == "ipinfo" and isinstance(payload.get("loc"), str) and "," in payload["loc"]:
                lat_s, lon_s = payload["loc"].split(",", 1)
                lat, lon = float(lat_s.strip()), float(lon_s.strip())
                city = payload.get("city") or ""
                region = payload.get("region") or ""
                label = ", ".join(p for p in (city, region) if p) or None
                if -90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0:
                    return lat, lon, label
        except Exception as exc:
            log.debug(f"[DAYLIGHT] Geolocation provider {kind} unavailable: {exc}")
    return None


class DaylightSafetyGate:
    """
    Thread-safe solar-elevation safety gate supporting Option B (Night-Armed Standby).
    """

    def __init__(
        self,
        cfg: BombardeerConfig,
        cache_path: Optional[str] = None,
        clock_fn: Optional[Callable[[], datetime]] = None,
        geolocate_fn: Optional[Callable[[], Optional[Tuple[float, float, Optional[str]]]]] = None,
    ):
        self.cfg = cfg
        dl = cfg.daylight
        self._cache_path = cache_path or os.path.join(cfg.base_dir, "site_location.json")
        self._clock_fn = clock_fn or (lambda: datetime.now(timezone.utc))
        self._geolocate_fn = geolocate_fn or _default_ip_geolocate

        self._lock = threading.Lock()
        self._enabled = bool(dl.night_only_arm)
        self._max_sun_elev_deg = float(dl.max_sun_elevation_deg)
        self._auto_locate = bool(dl.auto_locate)

        self._lat: Optional[float] = None
        self._lon: Optional[float] = None
        self._location_source = "UNRESOLVED"
        self._location_label: Optional[str] = None

        self._cached_status: Optional[DaylightGateStatus] = None
        self._cached_mono: float = -1e9
        self._lookup_started = False
        self._stop_event = threading.Event()
        self._lookup_thread: Optional[threading.Thread] = None

        self._init_location(dl.latitude, dl.longitude)

    def _init_location(self, cfg_lat: Optional[float], cfg_lon: Optional[float]):
        if cfg_lat is not None and cfg_lon is not None:
            lat, lon = float(cfg_lat), float(cfg_lon)
            if -90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0:
                self._lat = lat
                self._lon = lon
                self._location_source = "CONFIG"
                self._location_label = f"{lat:.3f}, {lon:.3f} (config)"
                return
            log.warning(f"[DAYLIGHT] Ignoring out-of-range config coordinates ({lat}, {lon}).")

        # Fall back to persisted auto-located cache if present
        self._load_cached_location()

    def _load_cached_location(self):
        if not os.path.exists(self._cache_path):
            return
        try:
            with open(self._cache_path, "r", encoding="utf-8") as fh:
                raw = json.load(fh)
            lat = float(raw["latitude"])
            lon = float(raw["longitude"])
            if -90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0:
                self._lat = lat
                self._lon = lon
                self._location_source = "CACHED"
                self._location_label = raw.get("label") or f"{lat:.3f}, {lon:.3f}"
                log.info(f"[DAYLIGHT] Loaded cached site location: {self._location_label} ({lat:.3f}, {lon:.3f})")
        except Exception as exc:
            log.warning(f"[DAYLIGHT] Failed reading {self._cache_path}: {exc}")

    def _save_cached_location(self, lat: float, lon: float, label: Optional[str]):
        parent = os.path.dirname(os.path.abspath(self._cache_path))
        if parent:
            os.makedirs(parent, exist_ok=True)
        tmp_path = f"{self._cache_path}.tmp"
        try:
            with open(tmp_path, "w", encoding="utf-8") as fh:
                json.dump(
                    {
                        "latitude": round(lat, 5),
                        "longitude": round(lon, 5),
                        "label": label,
                        "updated_unix": round(time.time(), 1),
                    },
                    fh,
                    indent=2,
                )
            os.replace(tmp_path, self._cache_path)
        except Exception as exc:
            log.warning(f"[DAYLIGHT] Failed saving {self._cache_path}: {exc}")

    def resolve_location_once(self) -> bool:
        """
        Synchronously attempts one IP geolocation lookup if config coordinates are not set.
        Returns True if valid coordinates are now available.
        """
        with self._lock:
            if self._location_source == "CONFIG":
                return True
            if not self._auto_locate:
                return self._lat is not None and self._lon is not None

        res = self._geolocate_fn()
        if res is None:
            return False

        lat, lon, label = res
        if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
            return False

        with self._lock:
            if self._location_source == "CONFIG":
                return True
            self._lat = float(lat)
            self._lon = float(lon)
            self._location_source = "AUTO_IP"
            self._location_label = label or f"{lat:.3f}, {lon:.3f}"
            self._cached_status = None
            self._cached_mono = -1e9

        self._save_cached_location(lat, lon, label)
        log.info(f"[DAYLIGHT] Auto-located turret: {label or 'OK'} ({lat:.3f}, {lon:.3f})")
        return True

    def start_background_lookup(self):
        """Starts non-blocking background geolocation if manual config coordinates were not provided."""
        with self._lock:
            if self._lookup_started or self._location_source == "CONFIG" or not self._auto_locate:
                return
            self._lookup_started = True

        def _worker():
            delay = IP_RETRY_BASE_SEC
            while not self._stop_event.is_set():
                if self.resolve_location_once():
                    return
                self._stop_event.wait(timeout=delay)
                delay = min(IP_RETRY_MAX_SEC, delay * 2.0)

        self._lookup_thread = threading.Thread(target=_worker, daemon=True, name="DaylightGeoLocate")
        self._lookup_thread.start()

    def stop(self):
        self._stop_event.set()
        if self._lookup_thread is not None and self._lookup_thread.is_alive():
            self._lookup_thread.join(timeout=1.0)

    def set_enabled(self, enabled: bool):
        with self._lock:
            self._enabled = bool(enabled)
            self._cached_status = None
            self._cached_mono = -1e9
        log.info(f"[DAYLIGHT] Night-Only Arm gate {'ENABLED' if self._enabled else 'DISABLED'}.")

    def is_enabled(self) -> bool:
        with self._lock:
            return self._enabled

    def evaluate(self, force: bool = False) -> DaylightGateStatus:
        """Returns the current DaylightGateStatus (cached for CACHE_TTL_SEC to keep 50 Hz servo fast)."""
        now_mono = time.monotonic()
        with self._lock:
            if (
                not force
                and self._cached_status is not None
                and (now_mono - self._cached_mono) < CACHE_TTL_SEC
            ):
                return self._cached_status
            enabled = self._enabled
            max_elev = self._max_sun_elev_deg
            lat = self._lat
            lon = self._lon
            loc_src = self._location_source
            loc_label = self._location_label

        now_utc = self._clock_fn()
        if now_utc.tzinfo is None:
            now_utc = now_utc.replace(tzinfo=timezone.utc)
        else:
            now_utc = now_utc.astimezone(timezone.utc)

        clock_ok = now_utc.year >= MIN_VALID_YEAR
        sun_elev: Optional[float] = None
        next_trans: Optional[float] = None

        if clock_ok and lat is not None and lon is not None:
            sun_elev = round(compute_solar_elevation_deg(now_utc, lat, lon), 2)
            next_trans = estimate_next_transition_unix(now_utc, lat, lon, max_elev)

        if not enabled:
            live_allowed = True
            reason = "DISABLED"
        elif not clock_ok:
            live_allowed = False
            reason = "CLOCK_UNSYNCED"
        elif sun_elev is None:
            live_allowed = False
            reason = "LOCATION_UNKNOWN"
        elif sun_elev > max_elev:
            live_allowed = False
            reason = "DAYLIGHT_LOCKOUT"
        else:
            live_allowed = True
            reason = "NIGHT_ACTIVE"

        status = DaylightGateStatus(
            enabled=enabled,
            live_fire_allowed=live_allowed,
            daylight_standby=(enabled and not live_allowed),
            sun_elevation_deg=sun_elev,
            max_sun_elevation_deg=max_elev,
            latitude=round(lat, 5) if lat is not None else None,
            longitude=round(lon, 5) if lon is not None else None,
            location_source=loc_src,
            location_label=loc_label,
            reason=reason,
            next_transition_unix=next_trans,
        )

        with self._lock:
            self._cached_status = status
            self._cached_mono = now_mono
        return status

    def is_live_fire_allowed(self) -> bool:
        return self.evaluate().live_fire_allowed

    def get_status_dict(self) -> dict:
        return asdict(self.evaluate())
