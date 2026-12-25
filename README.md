# Keeping a car stable at 100 km/h

<p align="center">
  <img src="media/top_view.gif" alt="Top view of the same swerve at 100 km/h: the car without control spins, the car with MPC recovers and drives on straight" width="800">
</p>

Both cars get the same steering input, a fast swerve to one side and back. Without help the car spins. The other car recovers because a model predictive controller (MPC) adds a yaw moment, the kind of correction a real car makes by braking single wheels. Nobody steers back afterwards, so it drives on in a slightly different direction.

We tested it in Simulink on a nonlinear car model with 9 degrees of freedom, and compared it with PD and LQR control.

[Read the report (PDF)](docs/report.pdf)

## How it works

PD and LQR multiply the current error by gains that were computed beforehand. The MPC solves a small optimisation at every step and looks 0.3 s ahead. All of them can use at most 10,000 Nm.

Every 10 ms the MPC predicts the next 30 steps with a bicycle model: forward speed, lateral speed and yaw rate, with linear tyres. It looks for the yaw moments that keep four things small: the yaw-rate error, the sideslip, the slip of the rear tyres and the effort. Only the first step is used, then it starts again.

The moment limit is strict. The limits on sideslip (10°) and rear tyre slip (8°) can be exceeded at a high cost, because in a swerve this hard the car cannot always respect them, and strict limits could leave the solver without a valid plan. What happens after the 0.3 s is covered by a final cost, computed from the Riccati equation of the same model.

The solvers are C code generated with ACADO and compiled for Simulink. In all our runs they finished within the 10 ms step.

## Results

| | Yaw-rate error (RMS), 60 km/h | Yaw-rate error (RMS), 100 km/h | Time at the limit, 100 km/h |
|---|--:|--:|--:|
| No control | 0.205 rad/s | 0.630 rad/s (spins) | |
| PD | 0.064 rad/s | 0.189 rad/s | 12.3 % |
| LQR | 0.036 rad/s | 0.162 rad/s | 24.3 % |
| **MPC** | **0.036 rad/s** | **0.149 rad/s** | **11.3 %** |

At 60 km/h LQR is just as good. At 100 km/h the tyres are close to their limit, and there the MPC has the smallest error and needs the full moment less than half as often as LQR.

<p align="center">
  <img src="results/controllers_100kmh.png" alt="Yaw rate, yaw-rate error, sideslip and yaw moment against time at 100 km/h for the four cases" width="800"><br>
  <em>100 km/h. In the last plot LQR jumps between the two limits while the MPC stays smooth.</em>
</p>

**How far to look ahead.** At 100 km/h the error is 0.167 rad/s with 10 steps, 0.149 with 30 and 0.148 with 60. We stayed at 30.

**What to care about.** With more weight on following the driver the error drops to 0.137 rad/s, but the car slides up to 27°. With more weight on stability it slides about 1° and hardly turns. We chose the middle.

<p align="center">
  <img src="results/mpc_tuning_100kmh.png" alt="MPC response at 100 km/h with three sets of weights" width="800">
</p>

**What if the model is wrong?** We told the controller that the car is 20 % heavier than it really is, then that its tyres are 20 % softer. The error changed by less than 5 %.

The plots for 60 km/h and all the numbers are in [`results/`](results/).

## My contribution

I worked out how to approach the problem and wrote most of the code: the MPC formulation, the other controllers and the simulations that compare them. We were a team of five.

## Repository structure

```text
main.m               runs every simulation study
models/solvers/      compiled ACADO MPC solvers
src/                 controllers, simulation loop, error measures
scripts/             study definitions, figures, animation
results/             figures and tables
  histories/         saved time histories of every run
tests/               checks of the control maths
docs/report.pdf      report
media/               animation at the top of this page
```

Good files to start with: [`run_study.m`](src/run_study.m) runs the simulations, [`controller_settings.m`](src/controller_settings.m) has all gains and weights, [`mpc_terminal_cost.m`](src/mpc_terminal_cost.m) has the final cost.

## Setup and run

The plots and the animation only need Python 3.10 or newer, they are drawn from the saved simulations:

```bash
pip install .
python scripts/plot_results.py
python scripts/animate_top_view.py
```

To simulate again you need MATLAB and Simulink R2022b on Windows with the Control System Toolbox, and some files that are not in this repository. Copy them into `models/`:

- the Simulink model: `yaw_stability.slx`
- Delft-Tyre by TNO: `DelftTyre.p`, `readRDF.p`, `readTPF.p`, `TNO_car205_60R15.tir`, `TNO_FlatRoad.rdf`
- the compiled car model: `Nonlinear_sf.mexw64`

Then run `main` from the repository folder. It overwrites the files in `results/`. The checks of the control maths, `run tests/run_tests.m`, also work in GNU Octave and need none of those files.

## Team

Vedant Anand, Kai Henriquez, Nikhil Krishnapura Gopala Krishna, Francesco Marani and Leonardo Pedretti. TU Delft, MSc Robotics, 2025/26.

The car model and the first version of the Simulink model come from TU Delft, the tyre model is Delft-Tyre by TNO. The solvers contain code from [ACADO](https://acado.github.io/) and [qpOASES](https://github.com/coin-or/qpOASES) (both LGPL).

## Data and materials

The Simulink model is not included because it is based on TU Delft course material. The Delft-Tyre files and the compiled car model are licensed and are not included either. The controller code, the saved results and the plots are all here.
