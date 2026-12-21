# Simulink plant model

**Status: written, not run.** There was no MATLAB or Simulink where this was
built. The model is created by a script rather than committed as a `.slx`,
so the source stays reviewable as text and can be regenerated.

| File | What it does |
|---|---|
| `tms_params.m` | Plant parameters, generated from `model/tms_params.py` by `model/design.py` |
| `build_tms_plant.m` | Builds `tms_plant.slx`: a MATLAB Function block with the plant equations, an 8-state Integrator, input from the workspace, output to the workspace. Fixed-step ode4 at 0.1 s, the same as the C plant |
| `run_plant_equivalence.m` | Runs the Simulink model on the input profile of `src/tools/plant_trace.c` and compares it with the C plant's output (pass: every temperature within 0.01 K) |

## Run it (needs MATLAB + Simulink, R2021a or later)

```
./build/plant_trace > plant_trace.csv       # on Linux, in the repository
```
```matlab
cd simulink
build_tms_plant
run_plant_equivalence('../plant_trace.csv')
```

Expected: `PASS`. The Python and C versions of the same equations agree to
5e-8 K, so a failure here points at a typo in the block code or a solver
setting, not at the physics.

## Why the plant is a MATLAB Function block and not individual gain/sum blocks

One block holding the same equations as `plant.c` keeps the three versions
easy to compare line by line. A block-diagram version (one subsystem per
thermal node) reads better in a review and would be the next step once the
script has been run.

## Next steps once MATLAB is available

1. Run the two scripts above and record the result in the README.
2. Wrap the ECU's C code (`tms_app`) in a C MEX S-function so the controller
   runs inside Simulink against this plant (model-in-the-loop with the real C).
3. Optional: Embedded Coder from the Simulink controllers, compared with the
   hand-written C.
