"""Local projection helpers for RTK area mapping."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional


EARTH_RADIUS_M = 6378137.0


@dataclass
class GeoPoint:
    lat: float
    lon: float
    alt: float = 0.0


@dataclass
class LocalPoint:
    x: float
    y: float
    z: float = 0.0


class LocalProjection:
    """Small-area equirectangular projection with explicit origin."""

    def __init__(
        self,
        datum: str = "WGS84",
        central_meridian_deg: float = 120.0,
        scale_factor: float = 1.0,
        origin_lat: Optional[float] = None,
        origin_lon: Optional[float] = None,
        origin_alt: float = 0.0,
    ) -> None:
        self.datum = datum
        self.central_meridian_deg = float(central_meridian_deg)
        self.scale_factor = float(scale_factor)
        self.origin_lat = origin_lat
        self.origin_lon = origin_lon
        self.origin_alt = float(origin_alt)

    @property
    def has_origin(self) -> bool:
        return self.origin_lat is not None and self.origin_lon is not None

    def set_origin(self, lat: float, lon: float, alt: float = 0.0) -> None:
        self.origin_lat = float(lat)
        self.origin_lon = float(lon)
        self.origin_alt = float(alt)

    def _ensure_origin(self) -> None:
        if not self.has_origin:
            raise ValueError("projection origin not set")

    def forward(self, lat: float, lon: float, alt: float = 0.0) -> LocalPoint:
        """Project WGS84/CGCS-like lat/lon to local meters."""
        self._ensure_origin()
        lat0 = math.radians(float(self.origin_lat))
        dlat = math.radians(float(lat) - float(self.origin_lat))
        dlon = math.radians(float(lon) - float(self.origin_lon))
        x = dlon * math.cos(lat0) * EARTH_RADIUS_M * self.scale_factor
        y = dlat * EARTH_RADIUS_M * self.scale_factor
        return LocalPoint(x=x, y=y, z=float(alt) - float(self.origin_alt))

    def inverse(self, x: float, y: float, z: float = 0.0) -> GeoPoint:
        """Inverse projection from local meters to lat/lon."""
        self._ensure_origin()
        lat = float(self.origin_lat) + math.degrees(
            float(y) / (EARTH_RADIUS_M * self.scale_factor)
        )
        lat0 = math.radians(float(self.origin_lat))
        denom = EARTH_RADIUS_M * self.scale_factor * max(math.cos(lat0), 1e-12)
        lon = float(self.origin_lon) + math.degrees(float(x) / denom)
        return GeoPoint(lat=lat, lon=lon, alt=float(self.origin_alt) + float(z))

    def to_dict(self) -> dict:
        return {
            "datum": self.datum,
            "projection": "local_tangent_plane",
            "central_meridian_deg": self.central_meridian_deg,
            "scale_factor": self.scale_factor,
            "origin": {
                "lat": self.origin_lat,
                "lon": self.origin_lon,
                "alt": self.origin_alt,
            },
            "origin_xy": {"x": 0.0, "y": 0.0},
        }
