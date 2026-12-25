# Risk-Based Adaptive Camera Lens Assembly Cell: Simulation

Simulation and calculations for the project proposal *Risk-Based Adaptive Camera Lens Assembly Cell*,
ENGR 490 Term Assignment, Fall 2026, TED University.

The proposed robot cell measures each lens and housing with cameras, estimates the uncertainty `u`
of that measurement, and compares it with the tolerance `T` of the lens model. The ratio `k = T/u`
selects a fast, a careful or a recovery mode. This repository compares that strategy (A3) with
fixed-coordinate assembly (A1) and a single fixed strategy (A2, A2-N).

## Run

```
pip install -r requirements.txt
python lens_cell_simulation.py
```

The script runs in a few seconds and prints every calculated number of the report.
The random seed is fixed, so the output is identical on every run.

| Output | Report location |
|---|---|
| Uncertainty budget and k = T/u | Table 2, Section 3.2 |
| Glare range for which the conclusion holds | Section 3.2 |
| Peak contact force | Section 3.4 |
| Cycle time and nonconforming placements | Figure 1, Section 5.1 |
| Decision matrix | Table 3, Section 5.1 |
| Sensitivity | Table 4, Section 5.2 |
| Process times varied one at a time | Section 3.5 |
| Modes per lens family for A3 | Table C2, Appendix C |
| Further sensitivity cases | Table C3, Appendix C |
| Investment per cell | Table 7, Section 5.6 |
| Development budget | Table C6, Appendix C |

## How the simulation works

For each of one million simulated parts:

1. a lens family is drawn (T = 0.05, 0.10 or 0.20 mm);
2. an image quality is drawn from a log-normal distribution, for a first and a second image;
3. the combined uncertainty `u` and the ratio `k = T/u` are computed; the alternative's rule picks a mode;
4. if a second image is needed, both measurements are combined;
5. the process times of the chosen mode are added;
6. a random radial placement error is drawn; if it exceeds T, the placement is nonconforming.

A2, A2-N and A3 differ only in the tolerance their rule uses: the strictest lens (A2),
the nominal lens (A2-N) or each lens's own tolerance (A3).

## Assumptions

Values marked `ASSUMPTION` in the code have no published source: the loose lens family,
the production mix, the image quality distribution, the housing and fixture uncertainties,
all process times, the person-month rate and the sample allowance. The report explains each of them and tests how the results change.
The results come from a model, not from a built cell.

## Use of AI

The code was written with the help of an AI assistant (Claude, Anthropic) and was reviewed by the team.
