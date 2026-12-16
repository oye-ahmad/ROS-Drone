"""Geodetic helpers shared by every agent.

Every drone must convert GPS to the shared map frame with this same code, so
that all agents agree on where the boundary, the cells and each other are.
Frame: ROS ENU, x = East, y = North, z = Up, metres, origin = mission origin.
"""
import math

# WGS84 ellipsoid
_A = 6378137.0
_F = 1.0 / 298.257223563
_E2 = _F * (2.0 - _F)


def geodetic_to_ecef(lat_deg, lon_deg, alt_m):
    lat = math.radians(lat_deg)
    lon = math.radians(lon_deg)
    s, c = math.sin(lat), math.cos(lat)
    n = _A / math.sqrt(1.0 - _E2 * s * s)
    return ((n + alt_m) * c * math.cos(lon),
            (n + alt_m) * c * math.sin(lon),
            (n * (1.0 - _E2) + alt_m) * s)


def geodetic_to_enu(lat_deg, lon_deg, alt_m, lat0_deg, lon0_deg, alt0_m):
    """Exact WGS84 geodetic -> local ENU about (lat0, lon0, alt0)."""
    x, y, z = geodetic_to_ecef(lat_deg, lon_deg, alt_m)
    x0, y0, z0 = geodetic_to_ecef(lat0_deg, lon0_deg, alt0_m)
    dx, dy, dz = x - x0, y - y0, z - z0
    lat0, lon0 = math.radians(lat0_deg), math.radians(lon0_deg)
    sl, cl = math.sin(lat0), math.cos(lat0)
    so, co = math.sin(lon0), math.cos(lon0)
    e = -so * dx + co * dy
    n = -sl * co * dx - sl * so * dy + cl * dz
    u = cl * co * dx + cl * so * dy + sl * dz
    return e, n, u


def polygon_area(points):
    """Signed shoelace area of a 2-D polygon (positive = counter-clockwise)."""
    s = 0.0
    for i, (x1, y1) in enumerate(points):
        x2, y2 = points[(i + 1) % len(points)]
        s += x1 * y2 - x2 * y1
    return 0.5 * s


def _orient(a, b, c):
    v = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    eps = 1e-9
    return 0 if abs(v) < eps else (1 if v > 0 else -1)


def _on_segment(a, b, p):
    return (min(a[0], b[0]) - 1e-9 <= p[0] <= max(a[0], b[0]) + 1e-9 and
            min(a[1], b[1]) - 1e-9 <= p[1] <= max(a[1], b[1]) + 1e-9)


def segments_intersect(p1, p2, q1, q2):
    """True if closed segments p1-p2 and q1-q2 touch or cross."""
    o1, o2 = _orient(p1, p2, q1), _orient(p1, p2, q2)
    o3, o4 = _orient(q1, q2, p1), _orient(q1, q2, p2)
    if o1 != o2 and o3 != o4:
        return True
    return ((o1 == 0 and _on_segment(p1, p2, q1)) or
            (o2 == 0 and _on_segment(p1, p2, q2)) or
            (o3 == 0 and _on_segment(q1, q2, p1)) or
            (o4 == 0 and _on_segment(q1, q2, p2)))


def self_intersections(points):
    """Pairs of edge indices (i, j) that cross. Edge i joins vertex i to i+1."""
    n = len(points)
    bad = []
    for i in range(n):
        for j in range(i + 1, n):
            if j == i + 1 or (i == 0 and j == n - 1):
                continue  # neighbours share a vertex by design
            if segments_intersect(points[i], points[(i + 1) % n],
                                  points[j], points[(j + 1) % n]):
                bad.append((i, j))
    # neighbouring edges that fold back onto each other also overlap
    for i in range(n):
        a, b, c = points[i - 1], points[i], points[(i + 1) % n]
        ux, uy = a[0] - b[0], a[1] - b[1]
        vx, vy = c[0] - b[0], c[1] - b[1]
        lu, lv = math.hypot(ux, uy), math.hypot(vx, vy)
        if lu == 0.0 or lv == 0.0:
            continue
        # angle at b below ~0.06 deg: the second edge runs back along the first
        if abs(ux * vy - uy * vx) / (lu * lv) < 1e-3 and ux * vx + uy * vy > 0:
            bad.append(((i - 1) % n, i))
    return bad
