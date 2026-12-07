<div align="center">

# GTM Morphing Simulation

**NASA's Generic Transport Model simulation, extended for morphing-wing flight dynamics and control research.**

![MATLAB](https://img.shields.io/badge/MATLAB-0076A8?style=flat-square&logo=mathworks&logoColor=white)
![Simulink](https://img.shields.io/badge/Simulink-0076A8?style=flat-square)
[![MATLAB tests](https://github.com/jihoonlee91/morphing-uav-gtm-sim/actions/workflows/matlab.yml/badge.svg)](https://github.com/jihoonlee91/morphing-uav-gtm-sim/actions/workflows/matlab.yml)
[![Octave checks](https://github.com/jihoonlee91/morphing-uav-gtm-sim/actions/workflows/octave.yml/badge.svg)](https://github.com/jihoonlee91/morphing-uav-gtm-sim/actions/workflows/octave.yml)
[![Open in MATLAB Online](https://www.mathworks.com/images/responsive/global/open-in-matlab-online.svg)](https://matlab.mathworks.com/open/github/v1?repo=jihoonlee91/morphing-uav-gtm-sim&file=gtm_design/main.m)
[![Built on NASA GTM_DesignSim](https://img.shields.io/badge/built%20on-NASA%20GTM__DesignSim-e03c31?style=flat-square&logo=nasa&logoColor=white)](https://github.com/nasa/GTM_DesignSim)
![License](https://img.shields.io/badge/license-NASA%20Open%20Source%20Agreement-lightgrey?style=flat-square)

<img src="https://jihoonlee91.github.io/assets/figures/2023-self-scheduled-lpv-asymmetric-morphing-uav-1.webp" width="520" alt="NASA GTM-T2 subscale aircraft">

<sub>NASA GTM-T2, the 5.5 %-scale generic transport aircraft this simulation models</sub>

</div>

## Highlights

- NASA's open-source GTM-T2 (5.5 %-scale transport) nonlinear six-degree-of-freedom simulation with **independently telescoping left and right wingtips**: the aileron channels carry the morphing commands, and the aerodynamic increments are NASA's "left wingtip off" data (about 25 % of the semi-span) from the GTM-T2 aero database, scaled with the command (the full morphing aerodynamics and controllers live in [`morphing-uav-lpv-control`](https://github.com/jihoonlee91/morphing-uav-lpv-control)).
- Trimmable and linearizable across the envelope, so one model serves both controller design and nonlinear closed-loop testing.
- Tested in CI: trim and equilibrium, integration accuracy, unit consistency and the morphing aerodynamics run in MATLAB R2024b; the Simulink-free code also runs and is tested in GNU Octave.
- The shared simulation base for the *Sensors* 2023 / Ph.D. controllers in [`morphing-uav-lpv-control`](https://github.com/jihoonlee91/morphing-uav-lpv-control).

## Why

Morphing-wing control research needs a nonlinear, large-envelope flight simulation that can be trimmed, linearized, and closed-loop tested. NASA's open-source **GTM_DesignSim** provides exactly that for a subscale transport aircraft; this repository adds the wingtip-morphing effects and morphing analysis on top of it, and serves as the **shared simulation base** for the morphing projects in this account (e.g. [`morphing-uav-lpv-control`](https://github.com/jihoonlee91/morphing-uav-lpv-control)).

## The morphing model

| | |
|---|---|
| **Commands** | The left and right aileron surfaces (`AILL`, `AILR` in `simout.surf`) are the two wingtip commands, limited to ±25 by the servo models (NASA's aileron limit is ±20). **+25 retracts the wingtip by the NASA "wingtip off" amount (about 25 % of that semi-span); −25 extends it by the same amount.** The aircraft has no ailerons in this model: roll control comes from asymmetric span. |
| **Trim input** | `trimgtm`'s aileron variable moves the two tips antisymmetrically, `AILL = −δa`, `AILR = +δa`. Level flight at 100 kt trims with `δa = 0.86`. |
| **Aerodynamics** | `GTM_T2/Aero/Control Surfaces/Ailerons`. Each side adds NASA damage case 4 of the GTM-T2 database ("left wingtip off", loss of about 25 % of the left semi-span) times command/25: the static increment ΔC(α, β) plus the change in roll damping, (k<sub>p</sub>(α) − 1)·C<sub>p</sub>(α, p̂), where C<sub>p</sub> is the undamaged roll-rate (forced-oscillation) term and k<sub>p</sub> NASA's scale factor for the damaged wing. The right wing is the mirror image of the left wing (β, p and r change sign before the look-up, C<sub>Y</sub>, C<sub>l</sub>, C<sub>n</sub> after it). |
| **Extension** | There are no extended-wingtip data: negative commands are a linear extrapolation of the retraction data. |
| **Mass properties** | The `MorphingEffects` blocks (inertia and CG shift as a function of the tip commands) are placeholders that output zero, so mass, CG and inertia do **not** change with morphing in this repository. |
| **Reference code** | [`gtm_design/mfiles/morphing_increments.m`](gtm_design/mfiles/morphing_increments.m) computes the same increments in plain MATLAB/Octave; `tests/MorphingAeroTest.m` checks the Simulink block against it. |

<p align="center">
<img src="docs/figures/morphing_vs_controls.png" width="860" alt="Coefficient increments versus angle of attack of a left-wingtip retraction compared with ailerons, elevator and rudder">
</p>

<sub>Increments at zero sideslip from the GTM-T2 aero database: the morphing data (left wingtip retracted by about 25 % of the semi-span) next to full aileron (±30°), elevator (−20°) and rudder (−45°) deflections. The tip retraction gives a rolling moment of the same order as the ailerons, together with a lift loss (ΔC<sub>Z</sub> > 0). Regenerate with `docs/make_figures.m`.</sub>

<p align="center">
<img src="docs/figures/span_polars.png" width="860" alt="Lift coefficient, drag polar and lift-to-drag ratio for 50 to 150 percent span">
</p>

<sub>Lift, drag polar and L/D of the airframe with both wingtips moved together. 75 % span is the wingtip data; the dashed settings are the linear scaling of that increment that the simulation applies to any command, extrapolated beyond the data.</sub>

## Requirements

- MATLAB R2020b or later with Simulink (`gtm_design.slx` was saved in R2020b; CI runs R2024b)
- Control System Toolbox for `linmodel` and the examples that use `ss`/`damp`
- Precompiled S-function MEX binaries for Windows, macOS, and Linux are in `gtm_design/obj/`, so no C compiler is needed
- Optional: GNU Octave (tested with 8.4) for the parts that need no Simulink (aero database, analysis scripts, morphing reference, figures); headless figure export uses gnuplot and the FreeFont fonts Octave expects (`gnuplot-nox` and `fonts-freefont-otf` on Ubuntu)

## Quick start

```bash
git clone https://github.com/jihoonlee91/morphing-uav-gtm-sim.git
```

In MATLAB:

```matlab
cd morphing-uav-gtm-sim/gtm_design
setup   % add the required paths, open the model (run first)
main    % trim at 100 kt level flight, fly 30 s, plot the result
```

`main` prints the trim; at 100 kt and 800 ft it is α = 2.79°, elevator 2.65°, throttle 41.66 %, ailerons (antisymmetric morphing) 0.86, with a residual below 1e-8.

NASA's original quick-start guide is in `gtm_design/docs/gtm_design_QuickStart.doc`.

### Without MATLAB

The aero database, the morphing reference, the analysis scripts and the figures run in GNU Octave:

```bash
octave --no-gui --eval "cd tests; run_portable_tests"   # Simulink-free checks
octave --no-gui --eval "cd docs; make_figures"          # regenerates docs/figures/*.png
```

## Tests

From the repository root in MATLAB, `runtests("tests")` runs everything below; CI does the same on pushes to `main` and on pull requests ([`matlab.yml`](.github/workflows/matlab.yml)), and runs the portable checks and the figure script in GNU Octave ([`octave.yml`](.github/workflows/octave.yml)).

| Test | Checks |
|---|---|
| `tests/TrimTest.m` | level trims at 80/100/120 kt meet their targets and hold for 10 s of open-loop flight; true vs. equivalent airspeed follows the 1976 standard atmosphere; a 10 °/s steady turn has the coordinated-turn bank angle; `trimgtm` reports roll/pitch rates under the right names |
| `tests/IntegratorTest.m` | a free response flown with 1/100–1/800 s steps converges towards a 1/6400 s reference (observed order ≈ 2), and the default 1/200 s step is accurate to ~3e-5 ft/s over 5 s |
| `tests/MorphingAeroTest.m` | the morphing subsystem, run in a harness, matches `morphing_increments.m`, is mirror-symmetric, ignores the pitch rate, and loses roll damping when the tips retract |
| `tests/ExamplesTest.m` | NASA's `example1` runs, and the linearized model follows the nonlinear response to a morphing doublet |
| `tests/SmokeTest.m` | a fresh MATLAB loads, trims and flies the model |
| `tests/PortableTest.m` | the checks in `tests/portable/` (units and conversion constants, `euler321`, `seteomic`, the aero database, the morphing reference, wind-axis coefficients), which `tests/run_portable_tests.m` also runs in Octave |

## What's added for morphing

| File | Purpose |
|---|---|
| `gtm_design/gtm_design.slx` (`Aero/Control Surfaces/Ailerons`) | left/right wingtip morphing aerodynamics on the aileron channels (see above) |
| `gtm_design/gtm_design.slx` (`MorphingEffects` blocks) | placeholders for the morphing effects on inertia and CG; they output zero |
| `gtm_design/mfiles/morphing_increments.m` | plain-MATLAB/Octave reference of the morphing aerodynamics |
| `gtm_design/aero_analysis.m` | aerodynamic analysis of morphing configurations |
| `gtm_design/analysis/compare_control.m` | morphing vs. aileron/elevator/rudder effectiveness, lift and drag vs. span |
| `gtm_design/analysis/wind_axes_coeffs.m` | body-axis to drag/cross-wind/lift coefficients |
| `gtm_design/plot_result.m` | result plots for the morphing configuration |
| `gtm_design/example_sfunction.m` | example custom S-function (alongside NASA's `example1.m`–`example6.m`) |

<details>
<summary><b>Repository layout</b></summary>

- `gtm_design/setup.m` — adds the required MATLAB paths
- `gtm_design/main.m` — top-level simulation entry point
- `gtm_design/config/` — aircraft / damage / noise parameters and the polynomial aero database (`T2_polynomial_aerodatabase.mat`)
- `gtm_design/mfiles/` — simulation utilities (trim, linearization, workspace helpers, morphing reference)
- `gtm_design/analysis/` — morphing analysis scripts and helpers
- `gtm_design/libs/` — Simulink library blocks (`UserContent_lib.mdl`)
- `gtm_design/obj/` — precompiled MEX binaries (Windows / macOS / Linux) for the S-function blocks
- `gtm_design/docs/` — original NASA GTM_DesignSim documentation
- `gtm_design/gtm_design.slx` — the Simulink model; `gtm_design.slx.r2018b` is NASA's unmodified model and `gtm_design.slx.original` an earlier save of the morphing model, both kept for reference
- `tests/` — MATLAB tests; `tests/portable/` holds the checks that also run in Octave
- `docs/` — README figures and `make_figures.m`

</details>

<details>
<summary><b>Status of NASA's example scripts with the morphing model</b></summary>

Checked in MATLAB R2024b. `example2`, `example3`, `example4`, `example6` and `main` run. `example5` runs, but its spin trim does not converge with this model (residual ≈ 87). `example1` (linear vs. nonlinear doublet response) runs again: it used NASA's Input Generator block, which this model no longer has, and now feeds the doublets through the model's command subsystem; `tests/ExamplesTest.m` keeps it working.

</details>

## Research built on the GTM model

| Publication | Code |
|---|---|
| [Modeling and Simulation of Asymmetric Variable-Span Morphing Aircraft](https://jihoonlee91.github.io/papers/2019-asymmetric-morphing-modeling-sim-ko.html) — *KSAS Fall 2019 (in Korean)* | — |
| [Flight Control of Asymmetric Variable-Span Morphing Aircraft Using Nonlinear Dynamic Inversion](https://jihoonlee91.github.io/papers/2019-flight-control-nonlinear-dynamic-inversion.html) — *APISAT 2019* | — |
| [Aircraft Autopilot Design Using Asymmetric Variable-Span Wing Morphing](https://jihoonlee91.github.io/papers/2021-aircraft-autopilot-asymmetric-morphing.html) — *ICAS 2021* | — |
| [Self-Scheduled LPV Control of Asymmetric Variable-Span Morphing UAV](https://jihoonlee91.github.io/papers/2023-self-scheduled-lpv-asymmetric-morphing-uav.html) — *Sensors 2023* | [`morphing-uav-lpv-control`](https://github.com/jihoonlee91/morphing-uav-lpv-control) |
| [Self-Scheduled Parameter-Varying Control of Asymmetric Variable-Span Morphing UAV](https://jihoonlee91.github.io/papers/2023-phd-dissertation-lpv-asymmetric-morphing.html) — *Ph.D. dissertation, SNU 2023* | [`morphing-uav-lpv-control`](https://github.com/jihoonlee91/morphing-uav-lpv-control) |

## Citation

If you use this simulation, please cite the *Sensors* 2023 paper and NASA's GTM_DesignSim. GitHub's **Cite this repository** button uses [`CITATION.cff`](CITATION.cff); in BibTeX:

```bibtex
@article{lee2023selfscheduled,
  title   = {Self-Scheduled {LPV} Control of Asymmetric Variable-Span Morphing {UAV}},
  author  = {Lee, Jihoon and Kim, Seong-Hun and Lee, Hanna and Kim, Youdan},
  journal = {Sensors},
  volume  = {23},
  number  = {6},
  pages   = {3075},
  year    = {2023},
  doi     = {10.3390/s23063075}
}
```

## License and credits

Base simulation: [NASA GTM_DesignSim](https://github.com/nasa/GTM_DesignSim). This repository is a derivative of it and is distributed under the NASA Open Source Agreement 1.3 — see [`LICENSE.md`](LICENSE.md) and `LicenseAgreement.pdf`. GitHub's **Cite this repository** button uses [`CITATION.cff`](CITATION.cff). Background:

> Cunningham, K., Cox, D. E., Murri, D. G., and Riddick, S. E., "A Piloted Evaluation of Damage Accommodating Flight Control Using a Remotely Piloted Vehicle," AIAA-2011-6451, AIAA GNC Conference, Portland, OR, 2011.

<sub>Part of my Ph.D. research at the Seoul National University Flight Dynamics and Control Lab — more at <a href="https://jihoonlee91.github.io/">jihoonlee91.github.io</a>.</sub>
