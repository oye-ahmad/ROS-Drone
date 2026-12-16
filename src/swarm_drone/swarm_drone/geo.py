"""2-D polygon helpers for map-frame geometry (metres).

GPS <-> map conversion lives in geo_frame.py.
"""
import math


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
