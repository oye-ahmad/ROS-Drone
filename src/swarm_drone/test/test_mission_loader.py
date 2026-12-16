"""Unit tests for the mission file loader. Run: python3 -m pytest test/ (from src/swarm_drone)."""
import copy
import os

import pytest
import yaml

from swarm_drone.mission_loader import MissionError, load_mission, summary_lines, validate

HERE = os.path.dirname(os.path.abspath(__file__))
UET = os.path.join(HERE, '..', 'mission', 'uet_hostels_test_01.yaml')


@pytest.fixture(scope='module')
def base():
    with open(UET, encoding='utf-8') as f:
        return yaml.safe_load(f)


def refused(data, *fragments):
    """validate() must refuse data, and the error text must name every fragment."""
    with pytest.raises(MissionError) as info:
        validate(data, expected_id='uet_hostels_test_01')
    text = str(info.value)
    for frag in fragments:
        assert frag in text, f'{frag!r} not in:\n{text}'
    return info.value


def edit(base, fn):
    d = copy.deepcopy(base)
    fn(d)
    return d


# ---------------- the UET mission ----------------
def test_uet_mission_loads():
    m = load_mission(UET)
    assert m.mission_id == 'uet_hostels_test_01'
    assert m.frame_id == 'map'
    assert m.drones == ('uav1', 'uav2', 'uav3')
    assert m.drone_ids == (1, 2, 3)
    assert len(m.boundary_enu) == 4
    assert 40000 < m.area_m2 < 44000            # about 4.2 ha
    assert m.origin.alt_amsl_m == 520.0
    assert m.altitude_ref == 'origin_ground'
    assert (m.survey_alt_m, m.rtl_alt_m, m.geofence_ceiling_m) == (30.0, 40.0, 50.0)
    assert m.agreement.lease_s == 6.0
    assert m.partition.plan_confirm_timeout_s == 3.0
    assert m.cell_size_m == 20.0 and not m.cell_size_defaulted
    assert m.max_cell_size_m == pytest.approx(20.78, abs=0.01)
    assert m.obstacles_gps == () and m.priority == {}


def test_camera_footprint():
    c = load_mission(UET).camera
    w, d = c.footprint(30.0)
    assert w == pytest.approx(34.64, abs=0.01)
    assert d == pytest.approx(25.98, abs=0.01)
    assert c.vfov_deg == pytest.approx(46.83, abs=0.01)


def test_uet_boundary_in_enu():
    m = load_mission(UET)
    a_e, a_n = m.boundary_enu[0]                # A is north-east of the origin
    assert a_e == pytest.approx(64.2, abs=0.5)
    assert a_n == pytest.approx(80.8, abs=0.5)
    assert m.to_enu(m.origin.lat, m.origin.lon) == pytest.approx((0.0, 0.0, 0.0), abs=1e-6)


def test_summary_is_logged():
    from swarm_drone.mission_loader import log_mission
    lines = []
    log_mission(load_mission(UET), lines.append)
    text = '\n'.join(lines)
    for frag in ('uet_hostels_test_01', 'ground 520 m AMSL', 'survey 30 m', 'lease 6 s',
                 'travel 0.4', 'd_min 5 m', 'cell 20 m (set', 'plan confirm 3 s',
                 'use 10 %/km'):
        assert frag in text, frag
    assert lines == summary_lines(load_mission(UET))


def test_check_cli(tmp_path):
    from swarm_drone.mission_loader import main
    assert main([UET]) == 0
    bad = tmp_path / 'bad.yaml'
    bad.write_text('mission_id: bad\n')
    assert main([str(bad)]) == 1


# ---------------- optional fields ----------------
def test_optional_fields_default(base):
    d = edit(base, lambda d: [d.pop(k) for k in ('cell_size_m', 'priority', 'obstacles_gps')])
    m = validate(d, expected_id='uet_hostels_test_01')
    assert m.cell_size_m == 20.0 and m.cell_size_defaulted   # floor(26.0 x 0.8)
    assert m.priority == {} and m.obstacles_gps == ()


def test_optional_null_cell_size_defaults(base):
    m = validate(edit(base, lambda d: d.update(cell_size_m=None)), expected_id='uet_hostels_test_01')
    assert m.cell_size_defaulted


def test_priority_values(base):
    m = validate(edit(base, lambda d: d.update(priority={'s_0_3': 0.5})),
                 expected_id='uet_hostels_test_01')
    assert m.priority == {'s_0_3': 0.5}
    refused(edit(base, lambda d: d.update(priority={'s_0_3': 1.5})), 'priority.s_0_3')


def test_obstacle_accepted(base):
    sq = [[33.7698, 72.8245], [33.7698, 72.8248], [33.7695, 72.8248], [33.7695, 72.8245]]
    m = validate(edit(base, lambda d: d.update(obstacles_gps=[sq])), expected_id='uet_hostels_test_01')
    assert len(m.obstacles_gps) == 1


# ---------------- placeholders ----------------
@pytest.mark.parametrize('setter,path', [
    (lambda d: d['origin'].update(alt_amsl_m='<SITL reference>'), 'origin.alt_amsl_m'),
    (lambda d: d.update(cell_size_m='<set from camera footprint>'), 'cell_size_m'),
    (lambda d: d.update(strip_max_length_m='<set per mission>'), 'strip_max_length_m'),
    (lambda d: d['energy'].update(use_pct_per_km='TBD'), 'energy.use_pct_per_km'),
])
def test_placeholders_refused(base, setter, path):
    refused(edit(base, setter), f'{path}: placeholder value')


# ---------------- boundary ----------------
def test_missing_boundary(base):
    refused(edit(base, lambda d: d.pop('boundary_gps')), 'missing keys: boundary_gps')


def test_too_few_points(base):
    refused(edit(base, lambda d: d.update(boundary_gps=d['boundary_gps'][:2])), 'at least 3 points')


def test_malformed_point(base):
    refused(edit(base, lambda d: d['boundary_gps'].__setitem__(1, [33.77])), 'boundary_gps[1]')
    refused(edit(base, lambda d: d['boundary_gps'].__setitem__(1, ['north', 72.8])), 'must be a number')


def test_duplicate_adjacent_point(base):
    def dup(d):
        d['boundary_gps'].insert(2, list(d['boundary_gps'][1]))
    refused(edit(base, dup), 'duplicate adjacent point')


def test_repeated_closing_point(base):
    refused(edit(base, lambda d: d['boundary_gps'].append(list(d['boundary_gps'][0]))),
            'last point repeats the first')


@pytest.mark.parametrize('lat,lon', [(91.0, 72.82), (-90.5, 72.82), (33.77, 180.5), (33.77, -181.0)])
def test_gps_out_of_range(base, lat, lon):
    refused(edit(base, lambda d: d['boundary_gps'].__setitem__(0, [lat, lon])), 'boundary_gps[0]')


def test_swapped_lat_lon(base):
    refused(edit(base, lambda d: d['boundary_gps'].__setitem__(0, [72.824142, 33.771038])),
            'from the origin')


def test_self_intersecting_boundary(base):
    def bowtie(d):
        b = d['boundary_gps']
        b[1], b[2] = b[2], b[1]               # A C B D: edges A-C and B-D cross
    refused(edit(base, bowtie), 'crosses itself')


def test_collinear_spike(base):
    # A, B, then a point back along A-B: the boundary folds onto itself
    def spike(d):
        a, b = d['boundary_gps'][0], d['boundary_gps'][1]
        mid = [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2]
        d['boundary_gps'] = [a, b, mid, d['boundary_gps'][3]]
    refused(edit(base, spike), 'crosses itself')


def test_bad_origin(base):
    refused(edit(base, lambda d: d['origin'].update(lat=120.0)), 'origin.lat')
    refused(edit(base, lambda d: d['origin'].pop('alt_amsl_m')), 'origin.alt_amsl_m: missing')
    refused(edit(base, lambda d: d['origin'].update(alt_amsl_m='high')), 'origin.alt_amsl_m: must be a number')


def test_bad_obstacle(base):
    refused(edit(base, lambda d: d.update(obstacles_gps=[[[33.77, 72.824], [33.7701, 72.824]]])),
            'obstacles_gps[0]: needs at least 3 points')


# ---------------- ids ----------------
def test_mission_id_must_match_file(base):
    refused(edit(base, lambda d: d.update(mission_id='other_mission')), 'does not match the file name')


def test_bad_drone_ids(base):
    refused(edit(base, lambda d: d.update(drones=['uav1', 'uav1', 'uav2'])), 'listed more than once')
    refused(edit(base, lambda d: d.update(drones=['uav1', 'drone2'])), "'drone2' is not a name")
    refused(edit(base, lambda d: d.update(drones=[])), 'non-empty list')


def test_unknown_key(base):
    refused(edit(base, lambda d: d.update(cell_sise_m=10)), 'unknown keys: cell_sise_m')
    refused(edit(base, lambda d: d['heartbeat'].update(period=0.5)), "heartbeat: unknown keys ['period']")
    refused(edit(base, lambda d: d.update(obstacles=[])), 'unknown keys: obstacles')


# ---------------- altitude and cells ----------------
def test_cell_larger_than_footprint(base):
    refused(edit(base, lambda d: d.update(cell_size_m=21.0)), 'larger than the camera allows')


def test_bad_altitudes(base):
    refused(edit(base, lambda d: d.update(survey_alt_m=-5.0)), 'survey_alt_m: must be > 0')
    refused(edit(base, lambda d: d.update(survey_alt_m=55.0)), 'survey_alt_m: 55 m is above geofence_ceiling_m')
    refused(edit(base, lambda d: d.update(rtl_alt_m=60.0)), 'rtl_alt_m: 60 m is above geofence_ceiling_m')
    refused(edit(base, lambda d: d.update(survey_alt_m=48.0)), 'escape_climb_m = 53 m is above')
    refused(edit(base, lambda d: d.update(altitude_ref='amsl')), 'altitude_ref: must be one of')
    refused(edit(base, lambda d: d.pop('altitude_ref')), 'missing keys: altitude_ref')
    refused(edit(base, lambda d: d.update(frame_id='odom')), "frame_id: must be 'map'")


def test_bad_camera(base):
    refused(edit(base, lambda d: d['camera'].update(width_px=0)), 'camera.width_px')
    refused(edit(base, lambda d: d['camera'].update(hfov_deg=180)), 'camera.hfov_deg')
    refused(edit(base, lambda d: d['camera'].update(overlap=0.95)), 'camera.overlap')


def test_bad_weights_and_fractions(base):
    refused(edit(base, lambda d: d['bid_weights'].update(travel=0.5)), 'must sum to 1')
    refused(edit(base, lambda d: d.update(coverage_min_fraction=1.5)), 'coverage_min_fraction')
    refused(edit(base, lambda d: d.update(strip_max_length_m=10.0)), 'shorter than one cell')
    refused(edit(base, lambda d: d['energy'].update(reserve_pct=100.0)), 'energy.reserve_pct')
    refused(edit(base, lambda d: d['energy'].update(use_pct_per_km=0)), 'energy.use_pct_per_km')


# ---------------- timing ----------------
@pytest.mark.parametrize('section,key,value,fragment', [
    ('heartbeat', 'period_s', 1.5, 'heartbeat.period_s (1.5 s) must be less than heartbeat.suspect_timeout_s'),
    ('heartbeat', 'suspect_timeout_s', 2.5, 'heartbeat.suspect_timeout_s (2.5 s) must be less than agreement.ack_timeout_s'),
    ('agreement', 'ack_timeout_s', 5.0, 'agreement.ack_timeout_s (5 s) must be less than heartbeat.timeout_s'),
    ('agreement', 'lease_s', 4.0, 'must be <= agreement.lease_s'),
    ('heartbeat', 'timeout_s', 7.0, 'must be <= agreement.lease_s'),
    ('heartbeat', 'period_s', 0.0, 'heartbeat.period_s: must be > 0'),
    ('heartbeat', 'suspect_after_missed_acks', 1.5, 'must be a whole number'),
    ('partition', 'plan_confirm_timeout_s', 5.0, 'partition.plan_confirm_timeout_s (5 s) must be less than heartbeat.timeout_s'),
])
def test_timing_out_of_order(base, section, key, value, fragment):
    refused(edit(base, lambda d: d[section].update({key: value})), fragment)


def test_lease_equal_to_timeout_is_allowed(base):
    validate(edit(base, lambda d: d['agreement'].update(lease_s=5.0)), expected_id='uet_hostels_test_01')


def test_safety(base):
    refused(edit(base, lambda d: d['safety'].update(d_warn_m=4.0)), 'd_warn_m must be greater')
    refused(edit(base, lambda d: d['safety'].update(stale_after_s=0.5)), 'stale_after_s (0.5 s) must be longer')
    refused(edit(base, lambda d: d['safety'].update(v_max_mps=4.0)), 'v_max_mps (4) must be at least')
    refused(edit(base, lambda d: d['safety'].update(rate_hz=0)), 'safety.rate_hz')


def test_all_errors_reported_together(base):
    def many(d):
        d['cell_size_m'] = 25.0
        d['heartbeat']['period_s'] = 3.0
        d['drones'] = ['uav1', 'uav1']
    err = refused(edit(base, many), 'larger than the camera', 'must be less than', 'more than once')
    assert len(err.errors) >= 3


def test_unreadable_files(tmp_path):
    with pytest.raises(MissionError, match='cannot read file'):
        load_mission(str(tmp_path / 'nope.yaml'))
    p = tmp_path / 'broken.yaml'
    p.write_text('origin: {lat: [\n')
    with pytest.raises(MissionError, match='not valid YAML'):
        load_mission(str(p))
    p2 = tmp_path / 'list.yaml'
    p2.write_text('- 1\n- 2\n')
    with pytest.raises(MissionError, match='YAML mapping'):
        load_mission(str(p2))
