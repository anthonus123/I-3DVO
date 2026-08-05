"""Does overturning MORE actually buy achieved miss distance, or only settling time?

EXPLORATORY. Not scored against any criterion, and it changes nothing in the
repo -- Eq (2.32) is monkeypatched in a scratch process only.

`headroom2.py` says the settling-optimal turn magnitude is consistently *larger*
than Eq (2.32)'s. Eq (2.32) is `(|turn| + pi/2)/2`, i.e. a 50/50 blend of the
geometric minimum turn with 90 deg. Generalise the blend to a weight `w`:

    turn' = (1 - w)*|turn| + w*(pi/2),      w = 0.5 is Eq (2.32) exactly.

Three arms: `w = 0` (the raw geometric turn, Eq (2.32) removed), `w = 0.5` (the
baseline, regenerated in this harness so it is comparable), and `w = 0.75`
(overturn toward what the settling table prefers). If the achieved miss is flat
in `w`, Eq (2.32)'s overturn is not doing dynamics work and the settling-time
story does not transfer to position -- which is the reading `ANISOTROPY.md`
pre-registered.

`overturn2.py` imports the two factories below, so the sweep is behind `main()`.
"""
import sys

import numpy as np

sys.path.insert(0, "/home/anthony/Documents/GitRepos/I-3DVO")

import sim.velocity_obstacle as vo
from i3dvo.velocity_obstacle import Params
from sim.integrator import DYNAMIC, simulate
from sim.scenario import sample_encounter

N = 60
np.seterr(all="ignore")


def make_heuristic(w):
    def heuristic(turn):
        return np.sign(turn) * ((1 - w) * abs(turn) + w * np.pi / 2)
    return heuristic


def make_ellipse_turns(w):
    """`i3dvo.avoidance.ellipse_turns` with its inlined Eq (2.32) generalised.

    The ellipse branch does not call `dynamics_heuristic`; it inlines the same
    formula, so patching the function alone would leave elliptical encounters on
    the baseline and silently mix the arms.
    """
    def ellipse_turns(vx, vy, xcircle, ycircle, n_vertices):
        centroid = np.array([np.mean(vx), np.mean(vy)])
        apex_i = np.argmax(np.sqrt((vx - centroid[0]) ** 2
                                   + (vy - centroid[1]) ** 2))
        apex = np.array([vx[apex_i], vy[apex_i]])
        from_apex = np.sqrt((vx[apex_i] - vx) ** 2 + (vy[apex_i] - vy) ** 2)
        far_i = np.argmax(from_apex)
        a = from_apex[far_i] / 2
        xcenter = (vx[apex_i] + vx[far_i]) / 2
        ycenter = (vy[apex_i] + vy[far_i]) / 2
        b = np.min(np.sqrt((vx - xcenter) ** 2 + (vy - ycenter) ** 2))
        tilt = (apex - centroid) / np.linalg.norm(apex - centroid)
        ksi = np.arctan(tilt[1] / tilt[0])

        def inside(i):
            dx, dy = xcircle[i] - xcenter, ycircle[i] - ycenter
            return ((1 / a ** 2) * (dx * np.cos(ksi) + dy * np.sin(ksi)) ** 2
                    + (1 / b ** 2) * (dx * np.sin(ksi) - dy * np.cos(ksi)) ** 2) <= 1.01

        straight = n_vertices // 2 - 1
        pos_upper = straight
        while inside(pos_upper):
            pos_upper += 1
            if xcircle[pos_upper] < 0:
                pos_upper = straight
                break
        pos_lower = straight
        while inside(pos_lower):
            pos_lower -= 1
            if xcircle[pos_lower] < 0:
                pos_lower = straight
                break

        raw_upper = abs(np.arctan(ycircle[pos_upper] / xcircle[pos_upper]))
        raw_lower = -abs(np.arctan(ycircle[pos_lower] / xcircle[pos_lower]))
        h = make_heuristic(w)
        return h(raw_upper), h(raw_lower)
    return ellipse_turns


def main():
    print(f"n = {N} per cell, dynamic ownship, optimal plane, "
          f"1e-5 re-plan gate, saturation 3 m/s (D15)")
    print("w = 0.5 is Eq (2.32) exactly; w = 0 removes it; "
          "w = 0.75 overturns further")
    print(f"\n{'d_sens':>7s} {'w':>6s} {'collisions':>11s} {'min sep p5':>11s}"
          f" {'min sep med':>12s} {'turn med':>9s}")

    for d_sens in (4.0, 3.0):
        for w in (0.0, 0.5, 0.75):
            vo.dynamics_heuristic = make_heuristic(w)
            vo.ellipse_turns = make_ellipse_turns(w)

            rng = np.random.default_rng(20260727)
            params = Params(rpz=1.0, n_vertices=100, d_sens=d_sens)
            collided, seps, turns = 0, [], []
            for _ in range(N):
                scenario = sample_encounter(rng)
                run = simulate(scenario, params, model=DYNAMIC, trajectory=True)
                collided += int(run.collided)
                seps.append(run.min_separation)
                if run.states is not None and run.engagements:
                    v = run.states[-1, 3:6]
                    if np.linalg.norm(v) > 1e-9:
                        turns.append(np.degrees(np.arccos(
                            np.clip(v[0] / np.linalg.norm(v), -1, 1))))
            seps = np.array(seps)
            print(f"{d_sens:>7.0f} {w:>6.2f} {collided:>7d}/{N:<3d}"
                  f" {np.percentile(seps, 5):>11.3f} {np.median(seps):>12.3f}"
                  f" {(np.median(turns) if turns else float('nan')):>9.1f}")


if __name__ == "__main__":
    main()
