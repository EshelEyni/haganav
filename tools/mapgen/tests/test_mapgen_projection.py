import math

import pytest

from mapgen.projection import LocalProjection

CENTER = (32.0925, 34.9637)  # Rosh HaAyin


def vincenty_distance(lat1, lon1, lat2, lon2):
    """Geodesic distance on the WGS84 ellipsoid (Vincenty inverse), meters.

    Used only as an independent reference for the tests.
    """
    a = 6378137.0
    f = 1 / 298.257223563
    b = (1 - f) * a
    L = math.radians(lon2 - lon1)
    U1 = math.atan((1 - f) * math.tan(math.radians(lat1)))
    U2 = math.atan((1 - f) * math.tan(math.radians(lat2)))
    sinU1, cosU1, sinU2, cosU2 = math.sin(U1), math.cos(U1), math.sin(U2), math.cos(U2)
    lam = L
    for _ in range(200):
        sin_lam, cos_lam = math.sin(lam), math.cos(lam)
        sin_sigma = math.hypot(cosU2 * sin_lam, cosU1 * sinU2 - sinU1 * cosU2 * cos_lam)
        if sin_sigma == 0:
            return 0.0
        cos_sigma = sinU1 * sinU2 + cosU1 * cosU2 * cos_lam
        sigma = math.atan2(sin_sigma, cos_sigma)
        sin_alpha = cosU1 * cosU2 * sin_lam / sin_sigma
        cos2_alpha = 1 - sin_alpha**2
        cos2_sm = cos_sigma - 2 * sinU1 * sinU2 / cos2_alpha if cos2_alpha else 0.0
        C = f / 16 * cos2_alpha * (4 + f * (4 - 3 * cos2_alpha))
        lam_prev = lam
        lam = L + (1 - C) * f * sin_alpha * (
            sigma + C * sin_sigma * (cos2_sm + C * cos_sigma * (-1 + 2 * cos2_sm**2))
        )
        if abs(lam - lam_prev) < 1e-12:
            break
    u2 = cos2_alpha * (a * a - b * b) / (b * b)
    A = 1 + u2 / 16384 * (4096 + u2 * (-768 + u2 * (320 - 175 * u2)))
    B = u2 / 1024 * (256 + u2 * (-128 + u2 * (74 - 47 * u2)))
    d_sigma = B * sin_sigma * (
        cos2_sm + B / 4 * (cos_sigma * (-1 + 2 * cos2_sm**2)
                           - B / 6 * cos2_sm * (-3 + 4 * sin_sigma**2) * (-3 + 4 * cos2_sm**2))
    )
    return b * A * (sigma - d_sigma)


@pytest.fixture
def proj():
    return LocalProjection(*CENTER)


def test_center_is_the_origin(proj):
    x, y = proj.project(*CENTER)
    assert abs(x) < 1e-6 and abs(y) < 1e-6


def test_axes_point_east_and_north(proj):
    x, y = proj.project(CENTER[0] + 0.01, CENTER[1])  # a bit north
    assert y > 1000 and abs(x) < 1
    x, y = proj.project(CENTER[0], CENTER[1] + 0.01)  # a bit east
    assert x > 900 and abs(y) < 1


def test_known_offsets(proj):
    # Small steps match the WGS84 radii of curvature at the center:
    # M (north-south, meridian) and N (east-west, prime vertical).
    a, f = 6378137.0, 1 / 298.257223563
    e2 = f * (2 - f)
    s2 = math.sin(math.radians(CENTER[0])) ** 2
    m = a * (1 - e2) / (1 - e2 * s2) ** 1.5
    n = a / math.sqrt(1 - e2 * s2)
    step = math.radians(0.001)
    _, y = proj.project(CENTER[0] + 0.001, CENTER[1])
    assert y == pytest.approx(m * step, abs=0.01)  # about 110.89 m
    x, _ = proj.project(CENTER[0], CENTER[1] + 0.001)
    assert x == pytest.approx(n * math.cos(math.radians(CENTER[0])) * step, abs=0.01)  # about 94.40 m


@pytest.mark.parametrize(
    "dlat, dlon",
    [(0.045, 0.0), (0.0, 0.053), (0.032, 0.038), (-0.03, -0.04), (0.02, -0.05)],
)
def test_distance_from_center_matches_geodesic(proj, dlat, dlon):
    lat, lon = CENTER[0] + dlat, CENTER[1] + dlon
    x, y = proj.project(lat, lon)
    flat = math.hypot(x, y)
    true = vincenty_distance(*CENTER, lat, lon)
    assert true > 2500
    assert abs(flat - true) / true < 0.001  # the issue asks for 0.1%
    assert abs(flat - true) < 0.1  # in practice it is far better: under 10 cm


def test_distance_between_two_far_points(proj):
    a = (CENTER[0] - 0.02, CENTER[1] - 0.025)
    b = (CENTER[0] + 0.02, CENTER[1] + 0.025)
    ax, ay = proj.project(*a)
    bx, by = proj.project(*b)
    flat = math.hypot(bx - ax, by - ay)
    true = vincenty_distance(*a, *b)
    assert abs(flat - true) < 1.0  # issue: well under 1 m across the city
