"""Project WGS84 lat/lon to flat local meters around a city center.

We use a local tangent plane ("east-north-up", ENU) on the WGS84 ellipsoid:

1. Convert lat/lon (height 0) to Earth-centered x/y/z coordinates (ECEF).
2. Take the offset from the center point.
3. Rotate that offset into east and north axes at the center.

The plane touches the Earth at the center, so distances near the center are
almost exact. At 5 km from the center the error is a few millimeters, far
below the 0.1 m rounding of the map file. x points east, y points north.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

# WGS84 ellipsoid
WGS84_A = 6_378_137.0  # semi-major axis, meters
WGS84_F = 1.0 / 298.257223563  # flattening
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)  # first eccentricity squared


def _ecef(lat_deg: float, lon_deg: float) -> tuple[float, float, float]:
    lat = math.radians(lat_deg)
    lon = math.radians(lon_deg)
    sin_lat = math.sin(lat)
    # Radius of curvature in the prime vertical
    n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
    cos_lat = math.cos(lat)
    return (
        n * cos_lat * math.cos(lon),
        n * cos_lat * math.sin(lon),
        n * (1.0 - WGS84_E2) * sin_lat,
    )


@dataclass(frozen=True)
class LocalProjection:
    """Maps lat/lon to (x east, y north) meters around a fixed center."""

    center_lat: float
    center_lon: float

    def __post_init__(self) -> None:
        lat = math.radians(self.center_lat)
        lon = math.radians(self.center_lon)
        object.__setattr__(self, "_origin", _ecef(self.center_lat, self.center_lon))
        object.__setattr__(self, "_sin_lat", math.sin(lat))
        object.__setattr__(self, "_cos_lat", math.cos(lat))
        object.__setattr__(self, "_sin_lon", math.sin(lon))
        object.__setattr__(self, "_cos_lon", math.cos(lon))

    def project(self, lat: float, lon: float) -> tuple[float, float]:
        x, y, z = _ecef(lat, lon)
        ox, oy, oz = self._origin  # type: ignore[attr-defined]
        dx, dy, dz = x - ox, y - oy, z - oz
        sin_lat, cos_lat = self._sin_lat, self._cos_lat  # type: ignore[attr-defined]
        sin_lon, cos_lon = self._sin_lon, self._cos_lon  # type: ignore[attr-defined]
        east = -sin_lon * dx + cos_lon * dy
        north = -sin_lat * cos_lon * dx - sin_lat * sin_lon * dy + cos_lat * dz
        return east, north
