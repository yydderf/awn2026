#!/usr/bin/env python3
"""
gen_leo_trace.py -- build a LEO serving-satellite trace for one ground point.

Output: a CSV with one row per second over `--hours` hours:
    t_s, sat_id, elev_deg, slant_km, ho
where `sat_id` is the serving satellite, `elev_deg`/`slant_km` its elevation
and slant range seen from the vehicle, and `ho` = 1 if the serving satellite
changed at this second (a handover).

The OMNeT++ module NtnLinkManager reads this file and turns it into a
time-varying propagation delay and LoS probability for the LEO backup link.

Constellation source (pick one):
  * default: a synthetic Walker-delta model of Starlink Shell 1
    (550 km, 53 deg, 72 planes x 22 satellites, as in SpaceX's FCC filing and
    the Hypatia simulator), so the trace can be built fully offline;
  * --tle FILE: real TLEs (e.g. CelesTrak "starlink" group, 3-line format).

Serving-satellite policy (Starlink-like, see Mohan et al., WWW'24):
  the terminal is re-assigned only at global 15 s reconfiguration
  boundaries, to the highest-elevation satellite above the elevation mask.
  If the serving satellite drops below the mask between boundaries, a forced
  handover happens immediately.

Usage:
  python3 gen_leo_trace.py --out leo_trace.csv
  python3 gen_leo_trace.py --tle starlink.tle --alt-range 450 600 --out leo_trace_real.csv
  (leo/fetch_tle.sh downloads a Starlink TLE snapshot and runs this for you)
"""
import argparse
import math
from datetime import datetime, timezone

import numpy as np
from sgp4.api import Satrec, SatrecArray, WGS72, jday

MU_EARTH = 398600.4418        # km^3/s^2
R_EARTH = 6378.135            # km (WGS72 equatorial radius, matches sgp4)


# --------------------------------------------------------------------------
# Constellation construction
# --------------------------------------------------------------------------
def walker_delta(n_planes, sats_per_plane, inc_deg, alt_km, phase_f, epoch):
    """Return a list of Satrec objects for a Walker-delta constellation.

    Satellites are initialised directly with sgp4init (no TLE text needed).
    phase_f is the Walker phasing parameter F (0 <= F < n_planes).
    """
    a = R_EARTH + alt_km
    n_rad_s = math.sqrt(MU_EARTH / a ** 3)          # mean motion [rad/s]
    n_rad_min = n_rad_s * 60.0                      # sgp4 wants rad/min
    total = n_planes * sats_per_plane
    # sgp4 epoch: days since 1949-12-31 00:00 UT
    jd, fr = jday(epoch.year, epoch.month, epoch.day,
                  epoch.hour, epoch.minute, epoch.second)
    epoch_days = (jd + fr) - 2433281.5
    sats = []
    for p in range(n_planes):
        raan = 2 * math.pi * p / n_planes
        for s in range(sats_per_plane):
            # in-plane spacing plus inter-plane phase offset (Walker i:T/P/F)
            m_anom = 2 * math.pi * s / sats_per_plane \
                + 2 * math.pi * phase_f * p / total
            sat = Satrec()
            sat.sgp4init(WGS72, 'i', p * sats_per_plane + s, epoch_days,
                         0.0,            # bstar (no drag)
                         0.0, 0.0,       # ndot, nddot
                         1e-6,           # eccentricity (near-circular)
                         0.0,            # argument of perigee
                         math.radians(inc_deg),
                         m_anom % (2 * math.pi),
                         n_rad_min,
                         raan)
            sats.append(sat)
    return sats


def load_tle(path, alt_range=None):
    """Read a 2- or 3-line TLE file and return Satrec objects.

    alt_range=(min_km, max_km) keeps only satellites whose mean altitude is in
    that band, e.g. to drop satellites still raising their orbit or deorbiting.
    """
    lines = [l.rstrip() for l in open(path) if l.strip()]
    sats = []
    i = 0
    while i < len(lines) - 1:
        if lines[i].startswith('1 ') and lines[i + 1].startswith('2 '):
            sat = Satrec.twoline2rv(lines[i], lines[i + 1])
            n = sat.no_kozai / 60.0                          # rad/s
            alt = (MU_EARTH / n ** 2) ** (1 / 3) - R_EARTH
            if alt_range is None or alt_range[0] <= alt <= alt_range[1]:
                sats.append(sat)
            i += 2
        else:
            i += 1          # skip name line
    return sats


# --------------------------------------------------------------------------
# Geometry helpers
# --------------------------------------------------------------------------
def gmst_rad(jd_ut1):
    """Greenwich mean sidereal time (IAU 1982), radians."""
    t = (jd_ut1 - 2451545.0) / 36525.0
    g = 67310.54841 + (876600 * 3600 + 8640184.812866) * t \
        + 0.093104 * t * t - 6.2e-6 * t ** 3
    return math.radians((g % 86400) / 240.0)


def ground_ecef(lat_deg, lon_deg, h_km):
    """Spherical-Earth ECEF position of the ground point (km)."""
    lat, lon = math.radians(lat_deg), math.radians(lon_deg)
    r = R_EARTH + h_km
    return np.array([r * math.cos(lat) * math.cos(lon),
                     r * math.cos(lat) * math.sin(lon),
                     r * math.sin(lat)])


def elevation_and_range(sat_teme, gst, gnd_ecef):
    """Elevation angle [deg] and slant range [km] of satellites.

    sat_teme: (N,3) positions in TEME; rotated to ECEF with GMST only
    (polar motion and equation of equinoxes ignored: < 1 km error,
    irrelevant for delay modelling).
    """
    c, s = math.cos(gst), math.sin(gst)
    x = c * sat_teme[:, 0] + s * sat_teme[:, 1]
    y = -s * sat_teme[:, 0] + c * sat_teme[:, 1]
    z = sat_teme[:, 2]
    d = np.stack([x, y, z], axis=1) - gnd_ecef
    rng = np.linalg.norm(d, axis=1)
    up = gnd_ecef / np.linalg.norm(gnd_ecef)
    sin_el = (d @ up) / rng
    return np.degrees(np.arcsin(np.clip(sin_el, -1, 1))), rng


# --------------------------------------------------------------------------
# Main
# --------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--tle', help='real TLE file (default: synthetic Starlink Shell 1)')
    ap.add_argument('--alt-range', nargs=2, type=float, metavar=('MIN_KM', 'MAX_KM'),
                    help='with --tle: keep only satellites with mean altitude in this band '
                         '(e.g. 450 600 for operational Starlink satellites)')
    ap.add_argument('--lat', type=float, default=24.96,
                    help='ground latitude (default: Freeway 1, Taoyuan, Taiwan)')
    ap.add_argument('--lon', type=float, default=121.22)
    ap.add_argument('--start', default='2026-12-01T00:00:00',
                    help='UTC start time of the trace')
    ap.add_argument('--hours', type=float, default=24.0)
    ap.add_argument('--mask', type=float, default=25.0,
                    help='minimum elevation [deg] (25 deg as in Starlink/space_Veins)')
    ap.add_argument('--reconf', type=float, default=15.0,
                    help='global reconfiguration interval [s]')
    ap.add_argument('--planes', type=int, default=72)
    ap.add_argument('--per-plane', type=int, default=22)
    ap.add_argument('--inc', type=float, default=53.0)
    ap.add_argument('--alt', type=float, default=550.0)
    ap.add_argument('--phase', type=int, default=39,
                    help='Walker phasing F (Hypatia uses 39 for Starlink 550)')
    ap.add_argument('--out', default='leo_trace.csv')
    args = ap.parse_args()

    start = datetime.fromisoformat(args.start).replace(tzinfo=timezone.utc)
    if args.tle:
        sats = load_tle(args.tle, args.alt_range)
        src = f'TLE file {args.tle}'
        if args.alt_range:
            src += f' ({args.alt_range[0]:g}-{args.alt_range[1]:g} km)'
    else:
        sats = walker_delta(args.planes, args.per_plane, args.inc, args.alt,
                            args.phase, start)
        src = (f'synthetic Walker {args.inc}:{args.planes*args.per_plane}/'
               f'{args.planes}/{args.phase} @ {args.alt} km')
    arr = SatrecArray(sats)
    gnd = ground_ecef(args.lat, args.lon, 0.0)

    n_steps = int(args.hours * 3600)
    jd0, fr0 = jday(start.year, start.month, start.day,
                    start.hour, start.minute, start.second)

    rows = []
    serving = -1
    chunk = 600                                   # seconds per sgp4 batch
    for c0 in range(0, n_steps, chunk):
        secs = np.arange(c0, min(c0 + chunk, n_steps))
        jd = np.full(len(secs), jd0)
        fr = fr0 + secs / 86400.0
        err, pos, _ = arr.sgp4(jd, fr)            # pos: (nsat, ntime, 3)
        for k, t in enumerate(secs):
            el, rng = elevation_and_range(pos[:, k, :], gmst_rad(jd[k] + fr[k]), gnd)
            el[err[:, k] != 0] = -90.0
            ho = 0
            visible = el >= args.mask
            at_boundary = (t % args.reconf) == 0
            if serving < 0 or not visible[serving] or at_boundary:
                best = int(np.argmax(el)) if visible.any() else -1
                if best != serving:
                    ho = 1 if serving >= 0 else 0
                    serving = best
            if serving < 0:
                rows.append((t, -1, float('nan'), float('nan'), ho))
            else:
                rows.append((t, serving, el[serving], rng[serving], ho))

    with open(args.out, 'w') as f:
        f.write(f'# source: {src}; ground ({args.lat},{args.lon}); '
                f'start {args.start}Z; mask {args.mask} deg; reconf {args.reconf} s\n')
        f.write('t_s,sat_id,elev_deg,slant_km,ho\n')
        for r in rows:
            f.write(f'{r[0]},{r[1]},{r[2]:.3f},{r[3]:.3f},{r[4]}\n')

    el = np.array([r[2] for r in rows], float)
    rg = np.array([r[3] for r in rows], float)
    hos = sum(r[4] for r in rows)
    cov = np.isfinite(el).mean() * 100
    print(f'{src}: {len(sats)} sats, {n_steps} s')
    print(f'coverage {cov:.2f}%  handovers {hos} ({hos / (n_steps / 3600):.0f}/h)')
    print(f'elevation median {np.nanmedian(el):.1f} deg, '
          f'slant range median {np.nanmedian(rg):.0f} km '
          f'(one-way {np.nanmedian(rg) / 299792.458 * 1e3:.2f} ms)')


if __name__ == '__main__':
    main()
