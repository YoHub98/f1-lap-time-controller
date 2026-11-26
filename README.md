# Formula 1 Lap-Time Controller: Circuit of the Americas

Final project for **MAE 502 – Vehicle Control Systems**, University at Buffalo (Spring 2025).
Team **Max-JetSpeed**: Yogeshwar Gopal and teammates.

Closed-loop speed and steering control for an autonomous F1 car, modeled as a rear-wheel-drive
bicycle, driving a full lap of the 5.5 km Circuit of the Americas. The goal is the shortest lap time
that never exceeds the limits on lateral tire force, steering angle, steering rate and driving force.

![Driven path and speed for the two saved runs](media/f1-runs.png)

## Controller ("Smart Clamp + Recovery Boost")

**Reference path.** A blend of the track centerline and the inner boundary (`inside_weight = 0.15`),
so the car cuts toward each apex. Heading and curvature are computed along the arc length.

**Steering** (`Steering_control` in `MaxJetSpeed.m`)
- heading error to the path tangent, plus a Stanley-style cross-track term `atan(k·e/v)`
- a speed-adaptive lateral gain, damped when the car is far off-line or in a tight corner
- curvature feed-forward `0.8 · wheelbase · κ`
- adaptive PI on steering-angle error, with the rate clamped to ±0.25 rad/s and softened on straights

**Speed** (`Speed_control`)
- looks 10–30 m ahead for the sharpest curvature and clamps the target speed in steps (6 / 22 / 30 / 38 m/s)
- caps speed at `0.75 · sqrt(a_lat,max / κ)` so lateral force stays inside the friction limit
- limits acceleration of the speed target and releases the clamp once the road straightens ("recovery boost")
- adaptive PI on speed error, with driving and braking force limits that shrink in corners

## Results

| Run (`results/`) | Lap | Avg speed | Constraint violations |
|---|---|---|---|
| `aggressive_run.mat` | full lap in **187.65 s** | 29.4 m/s | ≈ 400 lateral-force violations per axle |
| `smart_clamp_run.mat` (final) | **927.35 s** (from the report) | 6.0 m/s | **0** |
| `constant_5ms_run.mat` | baseline | 5.0 m/s | 0 |

The final submission favors a constraint-safe lap: the speed reference `Path.v` is held at 6 m/s.
The two saved 6 m/s runs stopped at 400 s because of the simulation horizon. `MaxJetSpeed.m` now runs
for up to 1000 s so the lap can finish.

Full write-up: [docs/F1_Lap_Time_Report.pdf](docs/F1_Lap_Time_Report.pdf)

## Running it

The simulator, car model and track data belong to the course (© Prof. Chaozhe He, University at Buffalo)
and are not included. With the MAE502 project framework on the MATLAB path:

```matlab
addpath('path/to/MAE502_S2025_Project/Code', 'path/to/MAE502_S2025_Project/Code/Utilities')
MaxJetSpeed      % simulates the lap, saves results/smart_clamp_run.mat and a submission file
```

Set `Animation = 0` in the script for a much faster run without the live plot.

## Next step: closing the gap

The aggressive run shows the car can lap about 5× faster when it is allowed to exceed the force limits.
`MaxJetSpeed.m` already computes a curvature-based speed profile (`v_smooth`, 60% of the friction-limited
corner speed). Using it as `Path.v` (the commented line in the script) instead of the flat 6 m/s cap is the
obvious next experiment. It has not been re-simulated yet.

## Files

```
MaxJetSpeed.m         main script with the steering and speed controllers as local functions
results/              saved runs (t, y = [x y psi v gamma zv zgamma], u, violation counts) and team path
docs/                 project report (PDF)
media/f1-runs.png     plot above (drawn from results/*.mat)
```
