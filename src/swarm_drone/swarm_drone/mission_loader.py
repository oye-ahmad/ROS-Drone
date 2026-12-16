"""Load a mission YAML file (plan v4, section 3), check it, and return a Mission.

A mission that fails any check is refused as a whole: load_mission() raises
MissionError listing every problem found, so the operator can fix them in one
pass. Nothing here talks to ROS, so it can be unit-tested and used offline:

    ros2 run swarm_drone mission_check path/to/mission.yaml
"""
import math
import os
import re
import sys
from dataclasses import dataclass
from typing import Callable, Dict, List, Optional, Tuple

import yaml

from swarm_drone.geo import geodetic_to_enu, polygon_area, self_intersections

FRAME_ID = 'map'
ALTITUDE_REFS = ('origin_ground',)
MAX_VERTEX_DISTANCE_M = 2000.0   # a vertex further than this from the origin is a typo
MIN_CELL_SIZE_M = 1.0
DRONE_RE = re.compile(r'^uav([1-9][0-9]*)$')
MISSION_ID_RE = re.compile(r'^[a-z0-9][a-z0-9_-]*$')
PLACEHOLDER_RE = re.compile(r'<[^<>]*>|\bTODO\b|\bTBD\b|\?\?', re.IGNORECASE)

REQUIRED_KEYS = ('mission_id', 'frame_id', 'origin', 'altitude_ref', 'survey_alt_m',
                 'rtl_alt_m', 'geofence_ceiling_m', 'boundary_gps', 'drones',
                 'cruise_speed_mps', 'camera', 'strip_max_length_m',
                 'coverage_min_fraction', 'energy', 'bid_weights', 'agreement',
                 'heartbeat', 'partition', 'safety')
# optional key -> default used when it is left out
OPTIONAL_DEFAULTS = {'obstacles_gps': [], 'cell_size_m': None, 'priority': {}}


class MissionError(ValueError):
    """The mission file is invalid. .errors holds one message per problem."""

    def __init__(self, source, errors):
        self.source = source
        self.errors = list(errors)
        lines = '\n  - '.join(self.errors)
        super().__init__(f'invalid mission {source}:\n  - {lines}')


@dataclass(frozen=True)
class Origin:
    lat: float
    lon: float
    alt_amsl_m: float     # ground elevation at the origin; SITL home altitude


@dataclass(frozen=True)
class Camera:
    hfov_deg: float
    width_px: int
    height_px: int
    overlap: float

    @property
    def vfov_deg(self):
        """Vertical FOV from the horizontal FOV and the image aspect ratio."""
        half = math.atan(math.tan(math.radians(self.hfov_deg) / 2.0) * self.height_px / self.width_px)
        return math.degrees(2.0 * half)

    def footprint(self, height_m):
        """(width, depth) ground footprint in metres of a nadir camera at height_m."""
        w = 2.0 * height_m * math.tan(math.radians(self.hfov_deg) / 2.0)
        return w, w * self.height_px / self.width_px

    def max_cell_size(self, height_m):
        """Short footprint side x (1 - overlap): the largest cell one pass covers."""
        return min(self.footprint(height_m)) * (1.0 - self.overlap)


@dataclass(frozen=True)
class Energy:
    reserve_pct: float
    use_pct_per_km: float


@dataclass(frozen=True)
class Agreement:
    bid_window_s: float
    ack_timeout_s: float
    lease_s: float


@dataclass(frozen=True)
class Heartbeat:
    period_s: float
    suspect_timeout_s: float
    suspect_after_missed_acks: int
    timeout_s: float


@dataclass(frozen=True)
class Partition:
    plan_confirm_timeout_s: float
    hold_max_s: float


@dataclass(frozen=True)
class Safety:
    d_min_m: float
    d_warn_m: float
    horizon_s: float
    rate_hz: float
    stale_after_s: float
    v_max_mps: float
    escape_climb_m: float
    block_timeout_s: float


@dataclass(frozen=True)
class Mission:
    source: str
    mission_id: str
    frame_id: str
    origin: Origin
    altitude_ref: str
    survey_alt_m: float
    rtl_alt_m: float
    geofence_ceiling_m: float
    boundary_gps: Tuple[Tuple[float, float], ...]
    boundary_enu: Tuple[Tuple[float, float], ...]   # same order as the file
    obstacles_gps: Tuple[Tuple[Tuple[float, float], ...], ...]
    drones: Tuple[str, ...]
    drone_ids: Tuple[int, ...]
    cruise_speed_mps: float
    camera: Camera
    cell_size_m: float
    cell_size_defaulted: bool
    strip_max_length_m: float
    priority: Dict[str, float]
    coverage_min_fraction: float
    energy: Energy
    bid_weights: Dict[str, float]
    agreement: Agreement
    heartbeat: Heartbeat
    partition: Partition
    safety: Safety

    @property
    def area_m2(self):
        return abs(polygon_area(self.boundary_enu))

    @property
    def max_cell_size_m(self):
        return self.camera.max_cell_size(self.survey_alt_m)

    def to_enu(self, lat, lon, alt_amsl=None):
        """GPS -> shared map frame. alt_amsl defaults to the origin ground."""
        a = self.origin.alt_amsl_m if alt_amsl is None else alt_amsl
        o = self.origin
        return geodetic_to_enu(lat, lon, a, o.lat, o.lon, o.alt_amsl_m)


# ---------------------------------------------------------------------------
# readers: each appends a message to errs and returns None on a bad value
# ---------------------------------------------------------------------------
def _find_placeholders(node, path, out):
    if isinstance(node, str):
        if PLACEHOLDER_RE.search(node):
            out.append(f'{path or "file"}: placeholder value {node!r}; give a concrete value')
    elif isinstance(node, dict):
        for k, v in node.items():
            _find_placeholders(v, f'{path}.{k}' if path else str(k), out)
    elif isinstance(node, list):
        for i, v in enumerate(node):
            _find_placeholders(v, f'{path}[{i}]', out)


def _num(errs, d, key, where='', lo=None, hi=None, lo_open=False, hi_open=False,
         integer=False):
    name = f'{where}.{key}' if where else key
    if not isinstance(d, dict) or key not in d:
        errs.append(f'{name}: missing')
        return None
    v = d[key]
    if isinstance(v, str) and PLACEHOLDER_RE.search(v):
        return None   # already reported as a placeholder
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        errs.append(f'{name}: must be a number, got {v!r}')
        return None
    if not math.isfinite(v):
        errs.append(f'{name}: must be finite, got {v!r}')
        return None
    if integer and not float(v).is_integer():
        errs.append(f'{name}: must be a whole number, got {v!r}')
        return None
    v = int(v) if integer else float(v)
    if lo is not None and (v <= lo if lo_open else v < lo):
        errs.append(f'{name}: must be {">" if lo_open else ">="} {lo:g}, got {v:g}')
        return None
    if hi is not None and (v >= hi if hi_open else v > hi):
        errs.append(f'{name}: must be {"<" if hi_open else "<="} {hi:g}, got {v:g}')
        return None
    return v


def _pos(errs, d, key, where='', hi=1e6):
    return _num(errs, d, key, where, 0.0, hi, lo_open=True)


def _section(errs, data, key, keys):
    """Return the mapping data[key] if it has exactly keys, else None."""
    if key not in data:
        return None   # reported once as a missing key
    v = data[key]
    if not isinstance(v, dict):
        errs.append(f'{key}: must be a mapping with keys {", ".join(keys)}')
        return None
    extra = sorted(map(str, set(v) - set(keys)))
    if extra:
        errs.append(f'{key}: unknown keys {extra}')
    return v


def _gps_point(errs, p, name):
    if not isinstance(p, (list, tuple)) or len(p) != 2:
        errs.append(f'{name}: must be [lat, lon], got {p!r}')
        return None
    lat = _num(errs, {'lat': p[0]}, 'lat', name, -90.0, 90.0)
    lon = _num(errs, {'lon': p[1]}, 'lon', name, -180.0, 180.0)
    if lat is None or lon is None:
        return None
    return (lat, lon)


def _polygon(errs, raw, name, origin):
    """Check a GPS polygon; return (gps points, ENU points) or (None, None)."""
    if not isinstance(raw, list):
        errs.append(f'{name}: must be a list of [lat, lon] points')
        return None, None
    if len(raw) < 3:
        errs.append(f'{name}: needs at least 3 points, got {len(raw)}')
        return None, None
    pts = [_gps_point(errs, p, f'{name}[{i}]') for i, p in enumerate(raw)]
    if any(p is None for p in pts):
        return None, None
    ok = True
    seen = {}
    for i, p in enumerate(pts):
        if p in seen:
            j = seen[p]
            if i == len(pts) - 1 and j == 0:
                errs.append(f'{name}: last point repeats the first; list each corner once')
            elif i == j + 1:
                errs.append(f'{name}: points {j} and {i} are the same (duplicate adjacent point)')
            else:
                errs.append(f'{name}: points {j} and {i} are the same')
            ok = False
        seen.setdefault(p, i)
    if origin is None or not ok:
        return None, None
    enu = [geodetic_to_enu(lat, lon, origin.alt_amsl_m, origin.lat, origin.lon,
                           origin.alt_amsl_m)[:2] for lat, lon in pts]
    for i, (e, n) in enumerate(enu):
        d = math.hypot(e, n)
        if d > MAX_VERTEX_DISTANCE_M:
            errs.append(f'{name}[{i}]: {d:.0f} m from the origin (limit '
                        f'{MAX_VERTEX_DISTANCE_M:.0f} m); check for swapped lat/lon or a typo')
            ok = False
    if not ok:
        return None, None
    crossings = self_intersections(enu)
    if crossings:
        n = len(enu)
        desc = ', '.join(f'edge {i}-{(i + 1) % n} with edge {j}-{(j + 1) % n}' for i, j in crossings)
        errs.append(f'{name}: boundary crosses itself ({desc}); list the points in perimeter order')
        return None, None
    if abs(polygon_area(enu)) < 1.0:
        errs.append(f'{name}: encloses no area')
        return None, None
    return tuple(pts), tuple(enu)


# ---------------------------------------------------------------------------
def validate(data, source='<mission>', expected_id=None):
    """Check parsed YAML. Return a Mission or raise MissionError."""
    if not isinstance(data, dict):
        raise MissionError(source, ['file must contain a YAML mapping'])
    errs = []
    _find_placeholders(data, '', errs)

    missing = [k for k in REQUIRED_KEYS if k not in data]
    if missing:
        errs.append(f'missing keys: {", ".join(missing)}')
    unknown = sorted(map(str, set(data) - set(REQUIRED_KEYS) - set(OPTIONAL_DEFAULTS)))
    if unknown:
        errs.append(f'unknown keys: {", ".join(unknown)}')

    # ids and frame
    mission_id = data.get('mission_id')
    if 'mission_id' in data:
        if not isinstance(mission_id, str) or not MISSION_ID_RE.match(mission_id):
            errs.append(f'mission_id: lowercase letters, digits, _ and - only, got {mission_id!r}')
        elif expected_id is not None and mission_id != expected_id:
            errs.append(f'mission_id: {mission_id!r} does not match the file name {expected_id!r}')
    if 'frame_id' in data and data['frame_id'] != FRAME_ID:
        errs.append(f'frame_id: must be {FRAME_ID!r}, got {data["frame_id"]!r}')

    # origin
    origin = None
    o = _section(errs, data, 'origin', ('lat', 'lon', 'alt_amsl_m'))
    if o is not None:
        lat = _num(errs, o, 'lat', 'origin', -90.0, 90.0)
        lon = _num(errs, o, 'lon', 'origin', -180.0, 180.0)
        alt = _num(errs, o, 'alt_amsl_m', 'origin', -500.0, 9000.0)
        if None not in (lat, lon, alt):
            origin = Origin(lat, lon, alt)

    # boundary and obstacles
    boundary_gps = boundary_enu = None
    if 'boundary_gps' in data:
        boundary_gps, boundary_enu = _polygon(errs, data['boundary_gps'], 'boundary_gps', origin)
    obstacles = []
    raw_obs = data.get('obstacles_gps', OPTIONAL_DEFAULTS['obstacles_gps'])
    if not isinstance(raw_obs, list):
        errs.append('obstacles_gps: must be a list of polygons')
    else:
        for i, poly in enumerate(raw_obs):
            gps, _ = _polygon(errs, poly, f'obstacles_gps[{i}]', origin)
            if gps is not None:
                obstacles.append(gps)

    # drones
    drones = drone_ids = None
    if 'drones' in data:
        d = data['drones']
        if not isinstance(d, list) or not d:
            errs.append('drones: must be a non-empty list such as [uav1, uav2, uav3]')
        else:
            ids = []
            for name in d:
                m = DRONE_RE.match(name) if isinstance(name, str) else None
                if m:
                    ids.append(int(m.group(1)))
                else:
                    errs.append(f'drones: {name!r} is not a name like uav1')
            dup = sorted({str(n) for n in d if d.count(n) > 1})
            if dup:
                errs.append(f'drones: listed more than once: {", ".join(dup)}')
            if len(ids) == len(d) and not dup:
                drones, drone_ids = tuple(d), tuple(ids)

    # altitude
    ref = data.get('altitude_ref')
    if 'altitude_ref' in data and ref not in ALTITUDE_REFS:
        errs.append(f'altitude_ref: must be one of {", ".join(ALTITUDE_REFS)}, got {ref!r}')
    survey = _pos(errs, data, 'survey_alt_m', hi=500.0) if 'survey_alt_m' in data else None
    rtl = _pos(errs, data, 'rtl_alt_m', hi=500.0) if 'rtl_alt_m' in data else None
    ceiling = _pos(errs, data, 'geofence_ceiling_m', hi=500.0) \
        if 'geofence_ceiling_m' in data else None
    if ceiling is not None:
        for name, v in (('survey_alt_m', survey), ('rtl_alt_m', rtl)):
            if v is not None and v > ceiling:
                errs.append(f'{name}: {v:g} m is above geofence_ceiling_m ({ceiling:g} m)')

    cruise = _pos(errs, data, 'cruise_speed_mps', hi=50.0) if 'cruise_speed_mps' in data else None

    # camera and cells
    camera = None
    c = _section(errs, data, 'camera', ('hfov_deg', 'width_px', 'height_px', 'overlap'))
    if c is not None:
        h = _num(errs, c, 'hfov_deg', 'camera', 0.0, 170.0, lo_open=True)
        w = _num(errs, c, 'width_px', 'camera', 1, integer=True)
        hp = _num(errs, c, 'height_px', 'camera', 1, integer=True)
        ov = _num(errs, c, 'overlap', 'camera', 0.0, 0.9)
        if None not in (h, w, hp, ov):
            camera = Camera(h, w, hp, ov)

    limit = camera.max_cell_size(survey) if camera and survey else None
    cell, cell_defaulted = None, False
    if data.get('cell_size_m') is None:
        if limit is not None:
            cell, cell_defaulted = float(math.floor(limit)), True
            if cell < MIN_CELL_SIZE_M:
                errs.append(f'cell_size_m: the default from the camera is {limit:.2f} m, '
                            f'below {MIN_CELL_SIZE_M:g} m; fly higher or set a wider camera')
    else:
        cell = _num(errs, data, 'cell_size_m', '', MIN_CELL_SIZE_M)
        if cell is not None and limit is not None and cell > limit:
            fw, fd = camera.footprint(survey)
            errs.append(f'cell_size_m: {cell:g} m is larger than the camera allows: the footprint '
                        f'at {survey:g} m is {fw:.1f} x {fd:.1f} m, so with overlap '
                        f'{camera.overlap:g} the limit is {limit:.1f} m')

    strip = _pos(errs, data, 'strip_max_length_m', hi=10000.0) \
        if 'strip_max_length_m' in data else None
    if strip is not None and cell is not None and strip < cell:
        errs.append(f'strip_max_length_m: {strip:g} m is shorter than one cell ({cell:g} m)')

    priority = {}
    raw_pri = data.get('priority', OPTIONAL_DEFAULTS['priority'])
    if not isinstance(raw_pri, dict):
        errs.append('priority: must be a mapping strip_id -> 0..1')
    else:
        for k in raw_pri:
            v = _num(errs, raw_pri, k, 'priority', 0.0, 1.0)
            if v is not None:
                priority[str(k)] = v

    cov = _num(errs, data, 'coverage_min_fraction', '', 0.0, 1.0, lo_open=True) \
        if 'coverage_min_fraction' in data else None

    energy = None
    e = _section(errs, data, 'energy', ('reserve_pct', 'use_pct_per_km'))
    if e is not None:
        r = _num(errs, e, 'reserve_pct', 'energy', 0.0, 100.0, hi_open=True)
        u = _pos(errs, e, 'use_pct_per_km', 'energy', hi=100.0)
        if None not in (r, u):
            energy = Energy(r, u)

    weights = None
    bkeys = ('travel', 'path', 'battery', 'priority')
    b = _section(errs, data, 'bid_weights', bkeys)
    if b is not None:
        wv = {k: _num(errs, b, k, 'bid_weights', 0.0, 1.0) for k in bkeys}
        if None not in wv.values():
            if abs(sum(wv.values()) - 1.0) > 1e-6:
                errs.append(f'bid_weights: must sum to 1, got {sum(wv.values()):g}')
            else:
                weights = wv

    # timing
    agreement = heartbeat = partition = None
    g = _section(errs, data, 'agreement', ('bid_window_s', 'ack_timeout_s', 'lease_s'))
    if g is not None:
        vals = [_pos(errs, g, k, 'agreement', 600.0) for k in ('bid_window_s', 'ack_timeout_s', 'lease_s')]
        if None not in vals:
            agreement = Agreement(*vals)
    hb = _section(errs, data, 'heartbeat',
                  ('period_s', 'suspect_timeout_s', 'suspect_after_missed_acks', 'timeout_s'))
    if hb is not None:
        p = _pos(errs, hb, 'period_s', 'heartbeat', 60.0)
        s = _pos(errs, hb, 'suspect_timeout_s', 'heartbeat', 600.0)
        k = _num(errs, hb, 'suspect_after_missed_acks', 'heartbeat', 1, 100, integer=True)
        t = _pos(errs, hb, 'timeout_s', 'heartbeat', 600.0)
        if None not in (p, s, k, t):
            heartbeat = Heartbeat(p, s, k, t)
    pt = _section(errs, data, 'partition', ('plan_confirm_timeout_s', 'hold_max_s'))
    if pt is not None:
        pc = _pos(errs, pt, 'plan_confirm_timeout_s', 'partition', 600.0)
        hm = _pos(errs, pt, 'hold_max_s', 'partition', 3600.0)
        if None not in (pc, hm):
            partition = Partition(pc, hm)

    def less(n1, v1, n2, v2, strict=True, why=''):
        if not (v1 < v2 if strict else v1 <= v2):
            errs.append(f'timing: {n1} ({v1:g} s) must be {"less than" if strict else "<="} '
                        f'{n2} ({v2:g} s){why}')

    if agreement and heartbeat:
        chain = [('heartbeat.period_s', heartbeat.period_s),
                 ('heartbeat.suspect_timeout_s', heartbeat.suspect_timeout_s),
                 ('agreement.ack_timeout_s', agreement.ack_timeout_s),
                 ('heartbeat.timeout_s', heartbeat.timeout_s)]
        for (n1, v1), (n2, v2) in zip(chain, chain[1:]):
            less(n1, v1, n2, v2)
        less('heartbeat.timeout_s', heartbeat.timeout_s, 'agreement.lease_s', agreement.lease_s,
             strict=False, why=', or a lease could expire while its owner is only SUSPECT')
    if partition and heartbeat:
        less('partition.plan_confirm_timeout_s', partition.plan_confirm_timeout_s,
             'heartbeat.timeout_s', heartbeat.timeout_s,
             why=', so a cut-off drone stops before the others declare it LOST')
    if partition and agreement:
        less('partition.plan_confirm_timeout_s', partition.plan_confirm_timeout_s,
             'agreement.lease_s', agreement.lease_s)

    # safety
    safety = None
    skeys = ('d_min_m', 'd_warn_m', 'horizon_s', 'rate_hz', 'stale_after_s', 'v_max_mps',
             'escape_climb_m', 'block_timeout_s')
    sf = _section(errs, data, 'safety', skeys)
    if sf is not None:
        vals = [_pos(errs, sf, k, 'safety', 1000.0) for k in skeys]
        if None not in vals:
            safety = Safety(*vals)
            if safety.d_warn_m <= safety.d_min_m:
                errs.append('safety: d_warn_m must be greater than d_min_m')
            if heartbeat and safety.stale_after_s <= heartbeat.period_s:
                errs.append(f'safety: stale_after_s ({safety.stale_after_s:g} s) must be longer '
                            f'than heartbeat.period_s ({heartbeat.period_s:g} s), or every '
                            'drone would always look stale')
            if cruise is not None and safety.v_max_mps < cruise:
                errs.append(f'safety: v_max_mps ({safety.v_max_mps:g}) must be at least '
                            f'cruise_speed_mps ({cruise:g})')
            if survey is not None and ceiling is not None and \
                    survey + safety.escape_climb_m > ceiling:
                errs.append(f'safety: survey_alt_m + escape_climb_m = '
                            f'{survey + safety.escape_climb_m:g} m is above geofence_ceiling_m '
                            f'({ceiling:g} m)')

    if errs:
        raise MissionError(source, errs)
    return Mission(
        source=source, mission_id=mission_id, frame_id=data['frame_id'], origin=origin,
        altitude_ref=ref, survey_alt_m=survey, rtl_alt_m=rtl, geofence_ceiling_m=ceiling,
        boundary_gps=boundary_gps, boundary_enu=boundary_enu, obstacles_gps=tuple(obstacles),
        drones=drones, drone_ids=drone_ids, cruise_speed_mps=cruise, camera=camera,
        cell_size_m=cell, cell_size_defaulted=cell_defaulted, strip_max_length_m=strip,
        priority=priority, coverage_min_fraction=cov, energy=energy, bid_weights=weights,
        agreement=agreement, heartbeat=heartbeat, partition=partition, safety=safety)


def load_mission(path):
    """Read and validate a mission file. Raises MissionError on any problem."""
    try:
        with open(path, encoding='utf-8') as f:
            data = yaml.safe_load(f)
    except OSError as exc:
        raise MissionError(path, [f'cannot read file: {exc}']) from exc
    except yaml.YAMLError as exc:
        raise MissionError(path, [f'not valid YAML: {exc}']) from exc
    stem = os.path.splitext(os.path.basename(path))[0]
    return validate(data, source=path, expected_id=stem)


def summary_lines(m: Mission) -> List[str]:
    """Human-readable settings, one per line, for the log."""
    c, g, h, p, s = m.camera, m.agreement, m.heartbeat, m.partition, m.safety
    fw, fd = c.footprint(m.survey_alt_m)
    corners = ', '.join(f'({e:.1f}, {n:.1f})' for e, n in m.boundary_enu)
    cell_note = 'default' if m.cell_size_defaulted else 'set'
    return [
        f'mission {m.mission_id} loaded from {m.source}',
        f'origin {m.origin.lat:.6f}, {m.origin.lon:.6f}, ground {m.origin.alt_amsl_m:g} m AMSL; '
        f'frame {m.frame_id} (ENU)',
        f'altitude ref {m.altitude_ref} (metres above origin ground): survey {m.survey_alt_m:g} m, '
        f'RTL {m.rtl_alt_m:g} m, geofence ceiling {m.geofence_ceiling_m:g} m',
        f'boundary {len(m.boundary_enu)} points, area {m.area_m2:.0f} m^2, ENU: {corners}',
        f'obstacles {len(m.obstacles_gps)}',
        f'drones {", ".join(m.drones)}, cruise {m.cruise_speed_mps:g} m/s',
        f'camera {c.hfov_deg:g} x {c.vfov_deg:.1f} deg ({c.width_px}x{c.height_px}), footprint at '
        f'{m.survey_alt_m:g} m {fw:.1f} x {fd:.1f} m, overlap {c.overlap:g}',
        f'cell {m.cell_size_m:g} m ({cell_note}; camera limit {m.max_cell_size_m:.1f} m), '
        f'strip max {m.strip_max_length_m:g} m, coverage min {m.coverage_min_fraction:g}, '
        f'priorities {len(m.priority)}',
        f'energy reserve {m.energy.reserve_pct:g} %, use {m.energy.use_pct_per_km:g} %/km',
        'bid weights ' + ', '.join(f'{k} {v:g}' for k, v in m.bid_weights.items()),
        f'timing heartbeat {h.period_s:g} s < suspect {h.suspect_timeout_s:g} s '
        f'< ack {g.ack_timeout_s:g} s < timeout {h.timeout_s:g} s <= lease {g.lease_s:g} s; '
        f'bid window {g.bid_window_s:g} s, suspect after {h.suspect_after_missed_acks} missed ACKs',
        f'partition plan confirm {p.plan_confirm_timeout_s:g} s, hold max {p.hold_max_s:g} s',
        f'safety d_min {s.d_min_m:g} m, d_warn {s.d_warn_m:g} m, horizon {s.horizon_s:g} s, '
        f'rate {s.rate_hz:g} Hz, stale after {s.stale_after_s:g} s, v_max {s.v_max_mps:g} m/s, '
        f'escape climb {s.escape_climb_m:g} m, block timeout {s.block_timeout_s:g} s',
    ]


def log_mission(m: Mission, log: Optional[Callable[[str], None]] = None):
    """Write the mission settings through log (default: print)."""
    log = log or print
    for line in summary_lines(m):
        log(line)


def main(argv=None):
    """mission_check: validate one or more mission files; exit 1 if any is invalid."""
    argv = sys.argv[1:] if argv is None else argv
    if not argv:
        print('usage: mission_check MISSION.yaml [...]', file=sys.stderr)
        return 2
    status = 0
    for path in argv:
        try:
            log_mission(load_mission(path))
            print('OK')
        except MissionError as exc:
            print(exc, file=sys.stderr)
            status = 1
    return status


if __name__ == '__main__':
    sys.exit(main())
