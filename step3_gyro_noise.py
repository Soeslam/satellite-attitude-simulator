"""
Satellite attitude control with a realistic gyro.

Step 3: the controller no longer sees the true body rate. It sees a
gyro measurement with noise and a constant bias, which is what a real
sensor gives you. Watch what that does to the pointing accuracy.
"""
import numpy as np
import matplotlib.pyplot as plt

rng = np.random.default_rng(42)      # fixed seed = repeatable results

I = np.diag([0.08, 0.10, 0.12])

theta = np.array([0.15, -0.10, 0.05])
omega = np.array([0.02, -0.01, 0.03])

Kp = np.diag([0.20, 0.25, 0.30])
Kd = np.diag([0.12, 0.14, 0.16])

tau_max = 0.02

# --- Gyro error model
gyro_bias = np.array([0.010, -0.008, 0.012])   # rad/s, constant offset
gyro_noise_std = 0.002                            # rad/s, random noise

dt = 0.05
t_end = 20.0
n = int(t_end / dt)

hist_theta, hist_tau, hist_meas = [], [], []

for k in range(n):
    hist_theta.append(theta.copy())

    # The controller only ever sees this:
    omega_meas = omega + gyro_bias + rng.normal(0.0, gyro_noise_std, 3)
    hist_meas.append(omega_meas.copy())

    tau = -Kp @ theta - Kd @ omega_meas      # note: measured rate, not true rate
    tau = np.clip(tau, -tau_max, tau_max)
    hist_tau.append(tau.copy())

    domega = np.linalg.solve(I, tau - np.cross(omega, I @ omega))
    omega = omega + domega * dt
    theta = theta + omega * dt

hist_theta = np.array(hist_theta)
hist_meas = np.array(hist_meas)
t = np.arange(n) * dt

fig, ax = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
ax[0].plot(t, np.degrees(hist_theta), label=["roll", "pitch", "yaw"])
ax[0].set_ylabel("attitude (deg)")
ax[0].set_title("With gyro bias and noise - pointing error no longer zero")
ax[0].legend()
ax[0].grid(True)

ax[1].plot(t, hist_meas[:, 0], lw=0.8, label="measured rate (x)")
ax[1].axhline(gyro_bias[0], color="r", ls="--", lw=1, label="true bias")
ax[1].set_xlabel("time (s)")
ax[1].set_ylabel("rate (rad/s)")
ax[1].legend()
ax[1].grid(True)

plt.tight_layout()
plt.savefig("gyro_noise.png", dpi=150)
plt.show()

print("final attitude error (deg):", np.degrees(hist_theta[-1]))
