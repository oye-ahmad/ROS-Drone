"""The shared map frame: GPS <-> local ENU metres about the mission origin.

Every agent builds the same MapFrame from the same mission file, so every
drone, cell and boundary point gets the same map coordinates on every drone.
Use this instead of mavros/local_position, which each drone measures from its
own take-off point.

Frame: ROS ENU, x = East, y = North, z = Up, metres, frame_id "map".
The origin is (origin.lat, origin.lon, origin.alt_amsl_m), so z is height
above the ground at the origin.

The conversion is the exact WGS84 geodetic -> ECEF -> ENU transform, the same
one GeographicLib's LocalCartesian and pymap3d's geodetic2enu use (the tests
check it against pymap3d to a micrometre). Over the ~300 m test area, flat map
distances differ from true ground distances by under 5 cm. It is written out here so the drones need no extra
package. Heights passed in and out are treated as heights on the ellipsoid
measured from the same zero as the origin's altitude, so use one altitude
reference throughout (the mission uses AMSL; the geoid offset is the same
for every point of a small area and cancels out).
"""
import math

FRAME_ID = 'map'

# WGS84 ellipsoid
WGS84_A = 6378137.0
WGS84_F = 1.0 / 298.257223563
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)
WGS84_B = WGS84_A * (1.0 - WGS84_F)


def geodetic_to_ecef(lat_deg, lon_deg, alt_m):
    lat, lon = math.radians(lat_deg), math.radians(lon_deg)
    s, c = math.sin(lat), math.cos(lat)
    n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * s * s)
    return ((n + alt_m) * c * math.cos(lon),
            (n + alt_m) * c * math.sin(lon),
            (n * (1.0 - WGS84_E2) + alt_m) * s)


def ecef_to_geodetic(x, y, z):
    """ECEF -> (lat_deg, lon_deg, alt_m), iterated to well below a millimetre."""
    lon = math.atan2(y, x)
    p = math.hypot(x, y)
    lat = math.atan2(z, p * (1.0 - WGS84_E2))
    for _ in range(20):
        s = math.sin(lat)
        n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * s * s)
        new = math.atan2(z + WGS84_E2 * n * s, p)
        done = abs(new - lat) < 1e-14
        lat = new
        if done:
            break
    s, c = math.sin(lat), math.cos(lat)
    alt = p * c + z * s - WGS84_A * math.sqrt(1.0 - WGS84_E2 * s * s)
    return math.degrees(lat), math.degrees(lon), alt


class MapFrame:
    """Local ENU frame about one origin. Immutable and cheap to call."""

    frame_id = FRAME_ID

    def __init__(self, lat0_deg, lon0_deg, alt0_m):
        self.lat0, self.lon0, self.alt0 = float(lat0_deg), float(lon0_deg), float(alt0_m)
        self._x0, self._y0, self._z0 = geodetic_to_ecef(self.lat0, self.lon0, self.alt0)
        la, lo = math.radians(self.lat0), math.radians(self.lon0)
        self._sl, self._cl = math.sin(la), math.cos(la)
        self._so, self._co = math.sin(lo), math.cos(lo)

    @classmethod
    def from_origin(cls, origin):
        """Build from a mission Origin (lat, lon, alt_amsl_m)."""
        return cls(origin.lat, origin.lon, origin.alt_amsl_m)

    def to_map(self, lat_deg, lon_deg, alt_m=None):
        """GPS -> (x East, y North, z Up) in metres. alt_m defaults to the origin altitude."""
        a = self.alt0 if alt_m is None else alt_m
        x, y, z = geodetic_to_ecef(lat_deg, lon_deg, a)
        dx, dy, dz = x - self._x0, y - self._y0, z - self._z0
        sl, cl, so, co = self._sl, self._cl, self._so, self._co
        e = -so * dx + co * dy
        n = -sl * co * dx - sl * so * dy + cl * dz
        u = cl * co * dx + cl * so * dy + sl * dz
        return e, n, u

    def to_gps(self, e, n, u=0.0):
        """(x East, y North, z Up) -> (lat_deg, lon_deg, alt_m)."""
        sl, cl, so, co = self._sl, self._cl, self._so, self._co
        dx = -so * e - sl * co * n + cl * co * u
        dy = co * e - sl * so * n + cl * so * u
        dz = cl * n + sl * u
        return ecef_to_geodetic(self._x0 + dx, self._y0 + dy, self._z0 + dz)

    def __repr__(self):
        return f'MapFrame({self.lat0:.7f}, {self.lon0:.7f}, {self.alt0:g})'
