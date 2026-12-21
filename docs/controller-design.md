# Controller design

`python3 model/design.py` computes every gain and matrix below from
`model/tms_params.py` and writes `src/ctrl/tms_gains_gen.h` plus
`docs/generated/design-report.md` (the numbers). A test fails if the committed
header is out of date.

## The control problem

- **Controlled variable:** hottest-cell temperature, as reported by the BMS
  over CAN (0.1 K resolution).
- **Manipulated variable (MV):** one thermal power command `Q_cmd` in watts:
  positive runs the chiller, negative runs the PTC heater. Range -5000 to
  +7000 W, rate limit 1500 W per 1 s period.
- **Time-varying constraint:** the chiller can only remove what the coolant
  can give up (`0.8 mdot c_p (T_cb - 2 °C)`) and what it is rated for at this
  ambient. The ECU computes this limit every period from measured values and
  gives it to every controller as its upper bound.
- **Shared, not compared:** pump flow, radiator fan and motor loop use the
  same laws for all four controllers, so the comparison is about the battery
  temperature loop only. Pump flow follows the larger of `|Q_cmd| / 4000 W`,
  `(T_cell - setpoint + 1) / 4 K` and `|I_pack| / 300 A`.
- **Period:** 1 s for all four. The MPC re-solves every 3 s.

All four controllers take the same `ctrl_in_t` and return `Q_cmd`; they are
single precision, use no heap, and run in bounded time.

## Linear model (for tuning, LQG and MPC)

States `[T_b, T_cb, Q_act]`, input `Q_cmd`, disturbances `[d_b, d_c]` (watts
into the pack and the coolant). Linearised at 0.15 kg/s pump flow:

```
A = [ -(UA_b+UA_pa)/C_b    UA_b/C_b               0      ]
    [  UA_b/C_cb          -(UA_b+UA_ca)/C_cb     -1/C_cb  ]
    [  0                    0                     -1/6 s   ]
B = [0, 0, 1/6]'
```

The pack is a huge heat store (300 kJ/K) with a tiny leak to ambient, so from
the controller's point of view it is almost an integrator. The useful
time-scale information is the lag through the actuator and the cold plate,
and that lag shrinks as pump flow rises (cold-plate conductance 198 W/K at
0.05 kg/s, 464 W/K at 0.30 kg/s).

## 1. PID

Fitted first-order-plus-dead-time model per pump flow (two-point method on
the step response), then the SIMC rule for an integrating process with
`τc = θ`: `Kc = 1 / (k' (τc + θ))`, `Ti = 4 (τc + θ)`, where `k' = K/τ`.

The fixed PID uses the 0.15 kg/s row (Kc ≈ 2546 W/K, Ti ≈ 528 s).

- Integral kept in watts, so changing gains does not bump the output.
- Anti-windup by back-calculation on the MV actually applied (after rate and
  capacity limits), tracking time 10 s.
- Derivative on measurement with a first-order filter is implemented but its
  time is 0: with 0.05 K noise and 0.1 K quantisation it only added chatter.
  So in practice this is a PI controller, stated plainly in the results.

## 2. Gain-scheduled PID

The same rule evaluated at five pump flows (0.05 to 0.30 kg/s). At run time
`Kc` and `Ti` are interpolated linearly on the commanded pump flow. Kc runs
from about 1430 W/K at low flow to 3310 W/K at full flow.

## 3. LQG

- **Estimator:** steady-state Kalman filter on the model augmented with the
  two disturbance states (random walks), measuring both the cell and the
  coolant temperature. With as many disturbance states as measurements the
  loop is offset-free: whatever the model gets wrong (ambient leak, pump flow
  different from 0.15 kg/s, Joule heat) ends up in `d_b, d_c`.
- **Target:** each period the steady state `(xs, us)` that holds `T_b` at the
  setpoint against the estimated disturbances is solved from
  `A xs + B us + E d = 0, T_b = r` (a precomputed 4x4 inverse).
- **Regulator:** `u = us - K (x̂ - xs)`, `K` from the discrete Riccati equation
  with weights `q = 1 K⁻²` on `T_b`, `r = 2e-7 W⁻²`.
- The KF is predicted with the MV actually applied, so saturation does not
  corrupt the estimate.

## 4. MPC

- Same estimator and target as LQG.
- Condensed QP over 40 moves of 3 s (120 s horizon):
  `min Σ q (T_b,k - r)² + r_u (u_k - us)² + r_du (u_k - u_k-1)²` plus a terminal
  cost `(x_N - xs)' P (x_N - xs)` with `P` from the Riccati equation, subject
  to `u_lo ≤ u_k ≤ u_hi` (the live chiller and heater limits).
- With the terminal cost the unconstrained MPC equals the LQR. A first
  version without it tracked 5 to 8 times worse than LQG; that was the
  horizon, not MPC, so the terminal cost was added before the comparison.
- **Solver:** accelerated projected gradient (FISTA with constant momentum for
  a strongly convex problem), warm-started from the shifted previous solution,
  **fixed 60 iterations**. Hessian condition number 4.9, so 60 iterations
  converge far below the sensor resolution, and the run time is fixed:
  60 x 40 x 40 multiply-adds per solve, no branches that depend on the data.
- Applies the first move and holds it for 3 periods.

## What the SIL comparison shows (see docs/sil-results.md)

1. **Capacity-limited cases look the same for every controller.** Fast
   charging at 38 °C and the -10 °C cold start keep the chiller or heater at
   its limit for most of the run, and then the controller has nothing to
   decide. Spending effort on a fancier controller does not help there; more
   chiller capacity, pre-conditioning or a lower charge power do.
2. **Disturbance rejection (after the first 10 minutes):** LQG and MPC hold
   the hottest cell 2 to 4 times closer to the setpoint than PID / GS-PID in
   urban, highway and track driving. They see the coolant temperature and
   estimate the heat load; the PIDs only see the cell temperature.
3. **MPC holds the same temperature as LQG with far less actuator movement.**
   With box limits on one MV and no knowledge of the future, MPC's temperature
   error equals LQG's (the terminal cost makes the unconstrained MPC an LQR).
   Its move penalty, though, cuts the total movement of the chiller/heater
   command by a factor of 2 to 3 (e.g. 206 vs 636 kW in urban_hot), which
   matters for compressor wear and noise. MPC would earn more with information
   LQG cannot use: a preview of the route or the planned fast charge
   (pre-cooling), temperature limits as constraints, or several MVs with
   energy prices. That is the next step, not done yet.
4. **Gain scheduling helps in the setpoint-step test** (lowest RMS and lower
   energy than the fixed PID) but slightly hurts regulation at low pump flow,
   where the scheduled gain is lower.
5. **Run time:** PID is a few hundred nanoseconds; the MPC solve is tens of
   microseconds on the x86 build host. Pi 4 / QNX numbers are still to be
   measured.

These are results from a model. The ranking depends on the model's accuracy,
especially the cold-plate lag and how fast the heat load changes.
