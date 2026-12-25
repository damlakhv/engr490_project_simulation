"""
Risk-Based Adaptive Camera Lens Assembly Cell - simulation and calculations
ENGR 490 Term Assignment, Fall 2026, TED University

Reproduces every calculated number in the report:
  Table 2   uncertainty budget and k = T/u          (Section 3.2)
  3.2       glare range for which the Table 2 conclusion holds
  3.4       peak contact force
  Figure 1  cycle time and nonconforming placements (Section 5.1)
  Table 3   decision matrix                         (Section 5.1)
  Table 4   sensitivity                             (Section 5.2)
  3.5       cycle-time sensitivity to assumed process times
  Table C2  modes per lens family for A3            (Appendix C)
  Table C3  further sensitivity cases               (Appendix C)
  Table 7   investment per cell                     (Section 5.6)
  Table C6  development budget                      (Appendix C)

Run:  pip install -r requirements.txt   then   python lens_cell_simulation.py
Every value marked ASSUMPTION has no published source; change it to see its effect.
"""
import math
import numpy as np

# ---------------------------------------------------------------- inputs
N = 1_000_000                               # simulated parts per case
SEED = 490                                  # same seed for every case -> same random parts

TOLERANCES = np.array([0.05, 0.10, 0.20])   # mm: precision, commercial (derived, Section 3.1), loose (ASSUMPTION)
SHARES = (1/3, 1/3, 1/3)                    # production mix, ASSUMPTION

PIXEL = 0.015                               # mm per pixel: 37 mm field of view / 2448 pixels
U_HOUSING = 0.5 * PIXEL                     # matt housing, 0.5 pixel, ASSUMPTION
U_CALIBRATION = 0.010                       # mm, fresh calibration (Section 3.2)
RP_FACTOR = math.sqrt(math.pi / 2) + 3 * math.sqrt(2 - math.pi / 2)   # ISO 9283 RP = 3.22 sigma in the plane
U_ROBOT = 0.03 / RP_FACTOR                  # UR7e +-0.03 mm (data sheet) -> 0.0093 mm
U_FIXTURE = 0.040                           # mm, fixture of A1, ASSUMPTION

IMAGE_MEDIAN = 1.0                          # pixels, log-normal median (typical image), ASSUMPTION
IMAGE_SPREAD = 0.6                          # log-normal spread, ASSUMPTION

def k_for(p):
    """Threshold k for a target probability in the two-axis (Rayleigh) case, Section 3.3."""
    return math.sqrt(-2 * math.log(1 - p))

K_FAST = k_for(0.9973)                      # 3.44
K_CAREFUL = k_for(0.9545)                   # 2.49

T_BASE, T_REMEASURE, T_CAREFUL, T_OPERATOR = 6, 2, 3, 20   # seconds, ASSUMPTION
T_A1 = 4                                                     # seconds, ASSUMPTION
ALTERNATIVES = ("A1", "A2", "A2-N", "A3")


def total_u(u_lens, u_cal=U_CALIBRATION):
    """Combined standard uncertainty per axis (Section 3.2, GUM)."""
    return np.sqrt(u_lens**2 + U_HOUSING**2 + u_cal**2 + U_ROBOT**2)


# ---------------------------------------------------------------- simulation
def simulate(alt, shares=SHARES, median=IMAGE_MEDIAN, u_cal=U_CALIBRATION, true_factor=1.0,
             k_fast=K_FAST, k_careful=K_CAREFUL, t_base=T_BASE, t_remeasure=T_REMEASURE,
             t_careful=T_CAREFUL, t_operator=T_OPERATOR):
    """
    One case for one alternative. Returns a dict with mean time, nonconforming share and mode shares.
    true_factor > 1 means the real uncertainty is larger than the software estimates.
    """
    rng = np.random.default_rng(SEED)
    # 1. lens family of each part
    T = rng.choice(TOLERANCES, N, p=shares)
    # 2. image quality of the first and (if needed) the second image, other lighting -> independent
    u_lens_1 = median * PIXEL * np.exp(IMAGE_SPREAD * rng.standard_normal(N))
    u_lens_2 = median * PIXEL * np.exp(IMAGE_SPREAD * rng.standard_normal(N))
    # 6. true radial placement error in units of u (two independent normal axes)
    radial = np.hypot(*rng.standard_normal((2, N)))

    if alt == "A1":                          # no camera, fixed point
        bad = radial * math.hypot(U_FIXTURE, U_ROBOT) > T
        return dict(time=T_A1, nonconf=bad.mean(), operator=0.0, bad=bad, T=T,
                    fast=np.ones(N, bool), careful=np.zeros(N, bool), op=np.zeros(N, bool))

    # 3. tolerance used by the decision rule: the only difference between A2, A2-N and A3
    rule_T = {"A2": min(t for t, s in zip(TOLERANCES, shares) if s > 0),   # strictest lens in production
              "A2-N": 0.10,                                               # nominal lens
              "A3": T}[alt]                                               # each lens its own tolerance
    u1 = total_u(u_lens_1, u_cal)
    u2 = total_u((u_lens_1**-2 + u_lens_2**-2) ** -0.5, u_cal)            # 4. both images combined
    fast = rule_T / u1 >= k_fast
    op = ~fast & (rule_T / u2 < k_careful)
    careful = ~fast & ~op

    # 5. time per part
    time = t_base + ~fast * t_remeasure + careful * t_careful + op * t_operator
    # 6. nonconforming: radial error larger than T among parts the robot placed
    u_used = np.where(fast, u1, u2) * true_factor
    bad = (radial * u_used > T) & ~op
    return dict(time=time.mean(), nonconf=bad.sum() / max((~op).sum(), 1), operator=op.mean(),
                bad=bad, T=T, fast=fast, careful=careful, op=op)


def line(*cols, w=(34, 12, 12, 12, 12)):
    print("".join(f"{str(c):<{w[0]}}" if i == 0 else f"{str(c):>{w[min(i, len(w) - 1)]}}"
                  for i, c in enumerate(cols)))


# ---------------------------------------------------------------- report
if __name__ == "__main__":
    print(f"Inputs: robot sigma {U_ROBOT:.4f} mm, k_fast {K_FAST:.2f}, k_careful {K_CAREFUL:.2f}\n")

    print("TABLE 2  Uncertainty budget and k = T/u")
    line("Condition", "u (mm)", "k T=0.05", "k T=0.10", "k T=0.20")
    for name, px, cal in (("Clean image", .5, .010), ("Typical image", 1, .010),
                          ("Glare", 2.5, .010), ("Clean, calibration drifted", .5, .030)):
        u = float(total_u(px * PIXEL, cal))
        line(name, f"{u:.4f}", *(f"{t / u:.2f}" for t in TOLERANCES))
    other = U_HOUSING**2 + U_CALIBRATION**2 + U_ROBOT**2
    lo = math.sqrt((0.05 / K_CAREFUL)**2 - other) / PIXEL
    hi = math.sqrt((0.20 / K_FAST)**2 - other) / PIXEL
    print(f"Glare conclusion (loose lens fast, precision lens not careful) holds for {lo:.2f} to {hi:.2f} pixels\n")

    print("SECTION 3.4  Peak force F = F_th + k_c * v * t_d  (F_th 1 N, t_d 20 ms)")
    for kc, v in ((10, 5), (10, 2), (20, 2)):
        print(f"  k_c {kc} N/mm, v {v} mm/s -> {1 + kc * v * 0.020:.1f} N")
    print()

    print("FIGURE 1  Base case, three lens families in equal shares")
    line("Alternative", "time (s)", "nonconf %", "operator %")
    base = {a: simulate(a) for a in ALTERNATIVES}
    for a, r in base.items():
        line(a, f"{r['time']:.1f}", f"{100 * r['nonconf']:.2f}", f"{100 * r['operator']:.1f}")
    print()

    print("TABLE 3  Decision matrix (weights: risk 0.35, time 0.25, cost 0.20, flexibility 0.20)")
    arm, rest = (34527 + 43544) / 2, 65000                    # USD, see Table 7 of the report
    sensor, cameras, computer, optics, software = (4600 + 6997) / 2, 2 * 2025, 2810, 3000, 15000
    cost = {"A1": arm + rest, "A2": arm + rest + sensor + cameras + computer + optics}
    cost["A2-N"] = cost["A2"]; cost["A3"] = cost["A2"] + software
    flex = {"A1": .25, "A2": .5, "A2-N": .5, "A3": 1.0}       # team judgement
    best_nc = min(r["nonconf"] for r in base.values()); best_t = min(r["time"] for r in base.values())
    best_c = min(cost.values())
    line("Alternative", "risk", "time", "cost", "flex", "total", w=(34, 8, 8, 8, 8, 8))
    for a, r in base.items():
        s = (best_nc / r["nonconf"], best_t / r["time"], best_c / cost[a], flex[a])
        total = .35 * s[0] + .25 * s[1] + .20 * s[2] + .20 * s[3]
        line(a, *(f"{x:.2f}" for x in s), f"{total:.2f}", w=(34, 8, 8, 8, 8, 8))
    print("Total with other weights (risk, time, cost, flexibility)")
    for w in ((.25, .25, .25, .25), (.20, .20, .40, .20), (1/6, 1/2, 1/6, 1/6)):
        totals = []
        for a, r in base.items():
            s = (best_nc / r["nonconf"], best_t / r["time"], best_c / cost[a], flex[a])
            totals.append(f"{a} {sum(x * y for x, y in zip(w, s)):.2f}")
        print("  " + ", ".join(f"{x:.2f}" for x in w) + "  ->  " + "   ".join(totals))
    print()

    print("TABLE 7  Investment per cell (USD): " + ", ".join(f"{a} {c:,.0f}" for a, c in cost.items() if a != "A2-N"))
    print()

    print("TABLE C6  Development budget (USD)")
    person_months = 5 + 5 + 6 + 6 + 7 + 6                     # WP1 to WP6, Appendix B
    personnel = person_months * 3000                          # 3,000 USD per person-month, ASSUMPTION
    prototype = round(cost["A3"] - 25000 - software, -2)      # engineering and software are in personnel
    samples = 3000                                            # sample lenses, reference target, ASSUMPTION
    contingency = round(0.10 * (personnel + prototype + samples), -2)
    print(f"  {person_months} person-months -> {personnel:,}; prototype {prototype:,.0f}; samples {samples:,}; "
          f"contingency {contingency:,.0f}; total {personnel + prototype + samples + contingency:,.0f}")
    print()

    def compare(title, cases, alts=("A2", "A3")):
        print(title)
        line("Case", *(f"{a} time" for a in alts), *(f"{a} nc %" for a in alts),
             w=(34, 10, 10, 10, 10, 10, 10))
        for name, kw in cases:
            rs = [simulate(a, **kw) for a in alts]
            cells = []
            for r in rs:
                cells.append("all to op" if r["operator"] > 0.999 else f"{r['time']:.1f}")
            for r in rs:
                cells.append("-" if r["operator"] > 0.999 else f"{100 * r['nonconf']:.2f}")
            line(name, *cells, w=(34, 10, 10, 10, 10, 10, 10))
        print()

    compare("TABLE 4  Sensitivity", [
        ("Base case", {}),
        ("Single lens type, T = 0.10", dict(shares=(0, 1, 0))),
        ("No precision lenses", dict(shares=(0, .5, .5))),
        ("Looser thresholds (k = 2 and 3)", dict(k_fast=3.0, k_careful=2.0)),
        ("True u is 1.3 times the estimate", dict(true_factor=1.3)),
    ])

    compare("TABLE C3  Further sensitivity cases", [
        ("Better images (median 0.7 px)", dict(median=0.7)),
        ("Poorer images (median 1.5 px)", dict(median=1.5)),
        ("10% precision lenses", dict(shares=(.1, .45, .45))),
        ("60% precision lenses", dict(shares=(.6, .2, .2))),
        ("Operator case takes 60 s", dict(t_operator=60)),
        ("Calibration drifted to 0.030 mm", dict(u_cal=0.030)),
        ("Calibration of both cameras", dict(u_cal=0.008 * math.sqrt(2))),
    ], alts=("A2", "A2-N", "A3"))

    print("SECTION 3.5  Process times varied one at a time")
    line("Changed time", "A2 (s)", "A3 (s)", "A3 faster")
    for name, kw in (("None", {}), ("Base 4 s", dict(t_base=4)), ("Base 10 s", dict(t_base=10)),
                     ("Second measurement 1 s", dict(t_remeasure=1)), ("Second measurement 4 s", dict(t_remeasure=4)),
                     ("Careful 1.5 s", dict(t_careful=1.5)), ("Careful 6 s", dict(t_careful=6)),
                     ("Operator 10 s", dict(t_operator=10)), ("Operator 60 s", dict(t_operator=60))):
        a2, a3 = simulate("A2", **kw)["time"], simulate("A3", **kw)["time"]
        line(name, f"{a2:.1f}", f"{a3:.1f}", f"{100 * (1 - a3 / a2):.0f}%")
    print()

    print("TABLE C2  A3 base case: modes and nonconforming placements per lens family")
    r = base["A3"]
    line("Lens family", "fast %", "careful %", "recovery %", "nonconf %")
    for t in TOLERANCES:
        m = r["T"] == t; placed = m & ~r["op"]
        line(f"T = {t:.2f} mm", *(f"{100 * x[m].mean():.1f}" for x in (r["fast"], r["careful"], r["op"])),
             f"{100 * r['bad'][placed].mean():.2f}")
