"""
Satellite attitude control - PD controller.

Step 2: add a proportional-derivative controller that drives the
attitude and the body rate to zero, and compare it with free drift.
"""
import numpy as np
import matplotlib.pyplot as plt

I = np.diag([0.08, 0.10, 0.12])      # inertia tensor (kg.m^2)

theta = np.array([0.15, -0.10, 0.05])   # initial attitude (rad)
omega = np.array([0.02, -0.01, 0.03])   # initial body rate (rad/s)

# --- Controller gains. Kp pulls the angle to zero, Kd damps the motion.
Kp = np.diag([0.20, 0.25, 0.30])
Kd = np.diag([0.12, 0.14, 0.16])

tau_max = 0.02    # reaction wheel torque limit (N.m)

dt = 0.05
t_end = 20.0
n = int(t_end / dt)

hist_theta, hist_omega, hist_tau = [], [], []

for k in range(n):
    hist_theta.append(theta.copy())
    hist_omega.append(omega.copy())

    # PD control law
    tau = -Kp @ theta - Kd @ omega
    tau = np.clip(tau, -tau_max, tau_max)      # wheel saturation
    hist_tau.append(tau.copy())

    # Euler's equation
    domega = np.linalg.solve(I, tau - np.cross(omega, I @ omega))

    omega = omega + domega * dt
    theta = theta + omega * dt

hist_theta = np.array(hist_theta)
hist_tau = np.array(hist_tau)
t = np.arange(n) * dt

fig, ax = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
ax[0].plot(t, np.degrees(hist_theta), label=["roll", "pitch", "yaw"])
ax[0].set_ylabel("attitude (deg)")
ax[0].set_title("PD attitude control - converges to zero")
ax[0].legend()
ax[0].grid(True)

ax[1].plot(t, hist_tau, label=["Tx", "Ty", "Tz"])
ax[1].set_xlabel("time (s)")
ax[1].set_ylabel("control torque (N.m)")
ax[1].legend()
ax[1].grid(True)

plt.tight_layout()
plt.savefig("pd_control.png", dpi=150)
plt.show()

err = np.degrees(np.abs(hist_theta[-1]))
print("final attitude error (deg):", err)
print("settling: attitude under 0.5 deg at t =",
      t[np.argmax(np.all(np.degrees(np.abs(hist_theta)) < 0.5, axis=1))], "s")
