# Satellite Attitude Control Simulator

Uncontrolled, the body drifts about 145 degrees in two minutes; the PD controller brings it back to zero in about six seconds against a 0.02 N·m reaction-wheel limit.

![PD control](pd_control.png)

A small, readable Python simulation of a satellite's rotational dynamics and
attitude control. Built to work through the ADCS problem end to end: rigid-body
dynamics, a PD controller with reaction-wheel saturation, and what a real gyro
does to pointing accuracy.

Everything runs with `numpy` and `matplotlib`. No simulator, no dependencies
beyond those two.

## What it shows

The three scripts build on each other:

**1. Free drift** (`step1_free_drift.py`)
A rigid body with an initial rate and no control torque. Euler's equation makes
the motion non-linear, and the attitude walks away to 145 degrees in two
minutes. This is the problem a control system has to solve.

![Free drift](free_drift.png)

**2. PD control** (`step2_pd_control.py`)
Adds a proportional-derivative controller and a reaction-wheel torque limit of
0.02 N·m. The same initial state now settles to zero in about six seconds, with
a small overshoot. The torque plot shows the wheel saturating at the start and
then backing off as the error shrinks.


**3. Gyro bias and noise** (`step3_gyro_noise.py`)
The controller no longer sees the true body rate. It sees a gyro measurement
with a constant bias of about 0.01 rad/s and Gaussian noise. The satellite now
settles at roughly 0.3 degrees of pointing error instead of zero, because the
controller believes it has stopped when it has not.

![Gyro bias and noise](gyro_noise.png)

Step 3 is the reason real spacecraft carry a second, absolute sensor: a star
tracker or a sun sensor. A gyro alone always drifts, so the rate has to be
corrected against something that does not.

## Physics

The attitude dynamics are Euler's rotational equation for a rigid body:

```
I * dω/dt = τ − ω × (I·ω)
```

where `I` is the inertia tensor, `ω` the body rate and `τ` the control torque.
The cross-product term is what makes the motion non-linear: the axes are
coupled, so a torque about one axis produces motion about the others.

The attitude itself is propagated by integrating the body rate:

```
θ = θ + ω · dt
```

This is a first-order integration of a small-angle approximation, which is
adequate for a demonstration but not for flight. A real implementation would
propagate a quaternion or a direction cosine matrix and normalise it every step.

## Control law

```
τ = −Kp·θ − Kd·ω
```

The proportional term pulls the attitude error to zero. The derivative term
damps the approach so the body does not overshoot and oscillate. Torque is then
clipped to the wheel limit:

```
τ = clip(τ, −τ_max, τ_max)
```

The gains in `step2` and `step3` are chosen by hand. A more rigorous approach
would place the closed-loop poles from the inertia tensor, or design an LQR
controller against a linearised model.

## Files

| File | Purpose |
| --- | --- |
| `step1_free_drift.py` | Uncontrolled dynamics, produces `free_drift.png` |
| `step2_pd_control.py` | PD control with saturation, produces `pd_control.png` |
| `step3_gyro_noise.py` | Adds a gyro error model, produces `gyro_noise.png` |

## Running it

```
pip install numpy matplotlib
python step2_pd_control.py
```

Each script writes its figure next to itself and prints the final attitude
error.

## Things to try

- Set `Kp` to 0.02: the controller is too weak and the satellite barely moves
  before the torque limit and the drift dominate.
- Set `Kp` to 2.0 and leave `Kd` alone: the response becomes oscillatory,
  because the damping ratio falls as the stiffness rises.
- Raise `gyro_bias` in step 3 and watch the steady-state pointing error grow in
  proportion.
- Add a simple complementary filter that fuses the gyro with an absolute
  attitude reference, and show the pointing error coming back to zero. That is
  the natural next step and the reason this project exists.

## Limitations

- Attitude is integrated as small Euler angles, not as a quaternion.
- The inertia tensor is diagonal and constant; no fuel slosh, no flexible
  appendages.
- The actuator is modelled as a pure torque limit, with no wheel speed limit,
  no friction and no momentum dumping.
- The gyro model is a constant bias plus white noise; real units add scale
  factor error, misalignment and temperature drift.

## Context

Written while rebuilding the attitude-determination problem from my final-year
project, where the sensor set was an IMU and an ESP32-CAM used as a star
tracker. This simulator isolates the control side of that problem so the
physics and the controller can be studied on their own.
