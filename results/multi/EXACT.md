# The exact solver: right, and not worth flying

Measured 2026-08-02 on this box, 150 samples per `N` for accuracy and 40 for
timing, seed 20260802. Raw output: `results/multi/exact.json`. Kill conditions
fixed in `paper/DIRECTIONS.md` §1 before the module existed.

**Condition 1 (optimality) passes. Condition 2 (speed) fires. Direction A is
dead on its own terms.** The useful finding is the one that fell out of testing
it: the cheap sampled search this was meant to replace is already essentially
optimal.

---

## What was built

`multi/exact.py`. At a fixed turn angle `θ` from the current heading the
candidate directions form a circle, and because the two basis vectors spanning
it are orthonormal and of equal length, **both** quantities the cone test needs
are affine in `(cos φ, sin φ)`:

    w·a  = p + q cos φ + r sin φ
    |w|² = m + 2u cos φ + 2n sin φ

so the cone boundary `(w·a)² = cos²α·|w|²` is a degree-two trigonometric
polynomial, and under `t = tan(φ/2)` a **real quartic** with closed-form roots.
Each obstacle blocks a union of arcs with exact endpoints. No complex
arithmetic, no sampling in azimuth.

**Verified against dense sampling, not against itself:** 0 disagreements in
400,000 samples (2000 per circle, 200 circles), including the degenerate case
where an intruder is inside the protected zone and `cos α = 0`.

## Condition 1 — optimality: passes

Turn saved against a 65536-point golden-angle lattice (its own resolution is
0.448°):

| `N` | samples | median saved | mean saved | worst lost | lattice better |
|---|---|---|---|---|---|
| 1 | 146 | 0.019° | 0.040° | 0.000° | **0** |
| 2 | 147 | 0.023° | 0.048° | 0.000° | **0** |
| 4 | 147 | 0.024° | 0.061° | 0.000° | **0** |
| 8 | 145 | 0.019° | 0.052° | 0.000° | **0** |
| 16 | 148 | 0.028° | 0.078° | 0.000° | **0** |
| 32 | 146 | 0.034° | 0.077° | 0.000° | **0** |

A lattice sixteen times denser than the shipped one never wins, anywhere. The
characterisation is correct.

**But the margin is 0.02–0.08°, not the 1.10° the prototype claimed.** §1 fixed
the verdict for exactly this case in advance — "an accuracy claim worth 1.1° is
not a paper", because `experiment_plane_family_dynamic` had already shown
differences of that size are invisible in closed loop. This is forty times
smaller than the number that was already too small.

## Condition 2 — speed: fires

Milliseconds per decision, this desktop:

| `N` | 4096-point lattice | exact | ratio |
|---|---|---|---|
| 1 | 0.565 | 5.216 | **9.2×** |
| 2 | 0.719 | 11.255 | 15.7× |
| 4 | 1.093 | 19.130 | 17.5× |
| 8 | 1.783 | 39.220 | 22.0× |
| 16 | 3.143 | 76.780 | 24.4× |
| 32 | 6.019 | 148.548 | 24.7× |

Run twice, the second time as the file of record. The accuracy and
infeasibility tables above are **identical** between the two runs (the search is
deterministic); the timings differ by 1–3 %, which is this desktop's noise.

§1 required it to **beat** the lattice on this desktop and on Pi-class
hardware. It is 10 to 25 times slower here, so the Pi measurement is moot. The
reason is structural rather than an optimisation gap: the lattice is one
vectorised `(4096, 3)` array operation per obstacle, which is what numpy is
best at, while the exact method needs root-finding per turn-circle per
obstacle. A vectorised closed-form quartic would help and would not close a
25× gap.

## The fallback claim is also unsupported

The measurement built to survive a speed failure was that a lattice can only
report "none of my 4096 samples was clear", which is not the same as the
feasible set being empty — and `policy.select` treats an empty set as the
trigger for the speed ladder, so a spurious empty commands an unnecessary speed
increase.

Measured over 900 encounters spanning `N = 1…32`: the lattice reported the set
empty **16 times**, and the exact test agreed **every time**. Zero spurious
empties, and zero disagreements the other way (which would have meant the exact
test was wrong).

A denser population does reach it — in a tighter spawn box at `N = 32` the
lattice reported empty 27 times in 40 and the exact test found an escape in 1.
That is a real rate of about 4 % *of reported empties*, in traffic dense enough
that almost everything is infeasible anyway. It is not enough to carry a claim,
and it is recorded here so nobody re-derives it as a promising lead.

`multi/exact.py::select_verified` — lattice first, exact only on the rungs the
lattice gave up on — is kept because its cost is `lattice + (rare) exact` rather
than `exact`, so the speed verdict above does not apply to it. But **it is a
mechanism without a demonstrated need**, and it should be described that way.

## What this actually established

Two things, both about the method that already existed:

- **The shipped 4096-point lattice is essentially optimal.** Within 0.03° of an
  exact solver at every `N` tested, and never wrong about infeasibility in the
  population the paper is scoped to. Combined with `experiment_plane_family`
  (the whole sphere beats twelve planes in 0 of 400 cases) and
  `experiment_plane_family_dynamic` (sphere, twelve planes and one plane
  indistinguishable over 900 closed-loop encounters), the *search* is now
  ablated from three directions: breadth does not matter, and neither does
  exactness. What matters is elsewhere — re-planning and the margin
  (`results/multi/MARGIN_RATE.md`).

- **A sampled search cannot audit itself, and that is a methodology point worth
  keeping.** The first version of the exact solver dropped double roots, because
  companion-eigenvalue roots of a tangency come back as a conjugate pair with a
  small imaginary part and an `imag == 0` filter discards them. An intruder
  inside the protected zone makes `cos α = 0`, which turns the quartic into a
  perfect square in which *every* root is double — so in dense traffic whole
  circles were classified from a single sample. The symptom was that the fine
  lattice beat the "exact" solver by 1–2°, and the obvious diagnosis — that the
  outer turn-angle scan was too coarse — was wrong but *appeared to work*, since
  quadrupling the scan did fix every case. Only fixing the roots showed the scan
  had never been the problem: 180 steps and 720 now give identical answers.
  A solver with two discretisations cannot tell you which one is at fault, and a
  sampled reference cannot tell "genuinely blocked" from "my breakpoints were
  wrong". It took the exact method to find the exact method's bug, and a
  65536-point reference to notice there was one.

## Not done

Exact event enumeration in the turn angle — the `O(N²)` pairwise intersection of
cone boundary curves on the speed sphere, which would remove the outer scan
entirely. It is the only route by which the speed condition could be revisited,
it is a substantially harder piece of algebra (three quadrics in `R³`), and on
the evidence above it would be spent buying 0.03°. Recorded as deliberately not
attempted, not as an oversight.
