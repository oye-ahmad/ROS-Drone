"""Tests for the shared map frame. Run: python3 -m pytest test/ (from src/swarm_drone)."""
import math
import os

import pytest

from swarm_drone.geo_frame import MapFrame, ecef_to_geodetic, geodetic_to_ecef
from swarm_drone.mission_loader import load_mission, main, plot_mission

HERE = os.path.dirname(os.path.abspath(__file__))
UET = os.path.join(HERE, '..', 'mission', 'uet_hostels_test_01.yaml')
ORIGIN = (33.770310, 72.823449, 520.0)
CORNERS = {'A': (33.771038, 72.824142), 'B': (33.769769, 72.825923),
           'C': (33.768636, 72.825506), 'D': (33.768330, 72.823329)}
# SITL homes used in the README: on the origin's latitude, 5 m apart going East
SITL_HOMES = [(33.7703100, 72.8234490), (33.7703100, 72.8235030), (33.7703100, 72.8235569)]


@pytest.fixture(scope='module')
def frame():
    return MapFrame(*ORIGIN)


def haversine(lat1, lon1, lat2, lon2, r=6371008.8):
    """Independent great-circle distance on a sphere (mean Earth radius)."""
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp, dl = p2 - p1, math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * r * math.asin(math.sqrt(a))


def test_origin_is_zero(frame):
    assert frame.to_map(*ORIGIN) == pytest.approx((0.0, 0.0, 0.0), abs=1e-9)
    assert frame.to_map(ORIGIN[0], ORIGIN[1]) == pytest.approx((0.0, 0.0, 0.0), abs=1e-9)
    assert frame.frame_id == 'map'


def test_axes_are_east_north_up(frame):
    e, n, _ = frame.to_map(ORIGIN[0], ORIGIN[1] + 0.001)     # a bit East
    assert e > 90 and abs(n) < 0.1
    e, n, _ = frame.to_map(ORIGIN[0] + 0.001, ORIGIN[1])     # a bit North
    assert n > 110 and abs(e) < 0.1
    assert frame.to_map(ORIGIN[0], ORIGIN[1], ORIGIN[2] + 30.0)[2] == pytest.approx(30.0, abs=1e-6)


@pytest.mark.parametrize('lat,lon,alt', [
    *[(la, lo, 520.0) for la, lo in CORNERS.values()],
    (33.7703, 72.8234, 556.0), (33.80, 72.80, 600.0), (33.70, 72.90, 400.0)])
def test_round_trip_within_a_centimetre(frame, lat, lon, alt):
    e, n, u = frame.to_map(lat, lon, alt)
    lat2, lon2, alt2 = frame.to_gps(e, n, u)
    assert frame.to_map(lat2, lon2, alt2) == pytest.approx((e, n, u), abs=0.01)
    assert lat2 == pytest.approx(lat, abs=1e-9)                # 1e-9 deg ~ 0.1 mm
    assert lon2 == pytest.approx(lon, abs=1e-9)
    assert alt2 == pytest.approx(alt, abs=1e-3)


@pytest.mark.parametrize('e,n,u', [(0, 0, 0), (100.0, -50.0, 30.0), (-300.0, 250.0, 5.0)])
def test_map_to_gps_and_back(frame, e, n, u):
    assert frame.to_map(*frame.to_gps(e, n, u)) == pytest.approx((e, n, u), abs=0.01)


def test_ecef_round_trip():
    for p in [(0.0, 0.0, 0.0), (33.77, 72.82, 520.0), (-35.36, 149.16, 584.0), (89.9, 10.0, 100.0)]:
        assert ecef_to_geodetic(*geodetic_to_ecef(*p)) == pytest.approx(p, abs=1e-6)


def test_side_lengths_match_independent_distance():
    m = load_mission(UET)
    pts = list(CORNERS.values())
    for i, side in enumerate(m.side_lengths_m):
        (la1, lo1), (la2, lo2) = pts[i], pts[(i + 1) % 4]
        # a sphere and the WGS84 ellipsoid differ by up to ~0.5 %
        assert side == pytest.approx(haversine(la1, lo1, la2, lo2), rel=0.005)


def test_side_lengths_match_geodesic():
    geod = pytest.importorskip('geographiclib.geodesic').Geodesic.WGS84
    m = load_mission(UET)
    pts = list(CORNERS.values())
    for i, side in enumerate(m.side_lengths_m):
        (la1, lo1), (la2, lo2) = pts[i], pts[(i + 1) % 4]
        # a flat local map stretches ground distance slightly: < 5 cm over 300 m here
        assert side == pytest.approx(geod.Inverse(la1, lo1, la2, lo2)['s12'], abs=0.05)


def test_matches_pymap3d(frame):
    pm = pytest.importorskip('pymap3d')
    for lat, lon in CORNERS.values():
        assert frame.to_map(lat, lon, 525.0) == pytest.approx(
            pm.geodetic2enu(lat, lon, 525.0, *ORIGIN), abs=1e-6)


def test_every_drone_gets_the_same_coordinates():
    """Each agent builds its own frame from the mission file; all must agree."""
    frames = [load_mission(UET).map_frame for _ in range(3)]
    for lat, lon in [*CORNERS.values(), *SITL_HOMES]:
        results = [f.to_map(lat, lon, 530.0) for f in frames]
        assert results[0] == results[1] == results[2]


def test_sitl_homes_match_their_spacing(frame):
    """The three README SITL homes sit 5 m apart on the East axis of the one map."""
    xs = []
    for lat, lon in SITL_HOMES:
        e, n, u = frame.to_map(lat, lon, 520.0)
        assert n == pytest.approx(0.0, abs=0.01)
        assert u == pytest.approx(0.0, abs=0.01)
        xs.append(e)
    assert xs == pytest.approx([0.0, 5.0, 10.0], abs=0.01)


def test_mission_boundary_in_map(frame):
    m = load_mission(UET)
    for (e, n), (lat, lon) in zip(m.boundary_enu, CORNERS.values()):
        assert (e, n) == pytest.approx(frame.to_map(lat, lon)[:2], abs=1e-9)
    assert m.vertex_labels == ('A', 'B', 'C', 'D')


def test_summary_has_area_and_sides():
    from swarm_drone.mission_loader import summary_lines
    text = '\n'.join(summary_lines(load_mission(UET)))
    assert 'area 42101 m^2' in text
    assert 'A-B 216.9 m' in text and 'D-A 309.7 m' in text


def test_plot(tmp_path):
    pytest.importorskip('matplotlib')
    out = tmp_path / 'map.png'
    plot_mission(load_mission(UET), str(out))
    assert out.read_bytes()[:8] == b'\x89PNG\r\n\x1a\n'
    out2 = tmp_path / 'cli.png'
    assert main([UET, '--plot', str(out2)]) == 0
    assert out2.exists()
