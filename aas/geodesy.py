"""WGS84 geodetic to local NED, for converting aerial-autonomy-stack tracks.

AAS reports track positions as latitude/longitude/altitude (`DroneObs.msg`) but
velocities already in NED. `i3dvo.escape_velocity` needs both in one Cartesian
frame, so positions are converted against PX4's local-position reference point
(`VehicleLocalPosition.ref_lat/ref_lon/ref_alt`), which is the same origin the
ownship's own `x/y/z` are expressed in.

This mirrors `GeographicLib::LocalCartesian` as used in AAS's
`px4_offboard.cpp`, except that this returns NED directly where GeographicLib
returns ENU. Agreement is exact to rounding for the metre-scale offsets that
matter here.
"""

import numpy as np

# WGS84 ellipsoid.
_A = 6378137.0
_F = 1.0 / 298.257223563
_E2 = _F * (2.0 - _F)


def geodetic_to_ecef(lat_deg, lon_deg, alt_m):
    """Geodetic coordinates to earth-centred, earth-fixed metres."""
    lat = np.radians(lat_deg)
    lon = np.radians(lon_deg)
    sin_lat, cos_lat = np.sin(lat), np.cos(lat)

    # Radius of curvature in the prime vertical.
    n = _A / np.sqrt(1.0 - _E2 * sin_lat ** 2)

    return np.array([(n + alt_m) * cos_lat * np.cos(lon),
                     (n + alt_m) * cos_lat * np.sin(lon),
                     (n * (1.0 - _E2) + alt_m) * sin_lat])


def geodetic_to_ned(lat_deg, lon_deg, alt_m, ref_lat_deg, ref_lon_deg, ref_alt_m):
    """Position relative to a reference point, as NED metres.

    `alt_m` and `ref_alt_m` must share a datum. AAS satisfies this within one
    autopilot type but not across them; see the `tracks` module docstring.
    """
    delta = (geodetic_to_ecef(lat_deg, lon_deg, alt_m)
             - geodetic_to_ecef(ref_lat_deg, ref_lon_deg, ref_alt_m))

    lat = np.radians(ref_lat_deg)
    lon = np.radians(ref_lon_deg)
    sin_lat, cos_lat = np.sin(lat), np.cos(lat)
    sin_lon, cos_lon = np.sin(lon), np.cos(lon)

    return np.array([
        -sin_lat * cos_lon * delta[0] - sin_lat * sin_lon * delta[1] + cos_lat * delta[2],
        -sin_lon * delta[0] + cos_lon * delta[1],
        -(cos_lat * cos_lon * delta[0] + cos_lat * sin_lon * delta[1] + sin_lat * delta[2]),
    ])
