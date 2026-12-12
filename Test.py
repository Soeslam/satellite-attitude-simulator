"""
Satellite attitude dynamics - free drift (no control).

This is step 1 of an ADCS simulator: we model a rigid body in orbit
and integrate Euler's rotational equation of motion.
"""
import numpy as np
import matplotlib.pyplot as plt

# --- Spacecraft inertia tensor (kg.m^2), a small satellite bus
I = np.diag([0.08, 0.10, 0.12])

# --- Initial attitude (rad): roll, pitch, yaw
theta = np.array([0.15, -0.10, 0.05])

# --- Initial angular velocity (rad/s): the body starts tumbling
omega = np.array([0.02, -0.01, 0.03])

dt = 0.05        # integration step (s)
t_end = 120.0    # simulated duration (s)
n = int(t_end / dt)

hist_theta = []
hist_omega = []

for k in range(n):
    hist_theta.append(theta.copy())
    hist_omega.append(omega.copy())

    # No control torque yet
    tau = np.zeros(3)

    # Euler's equation: I * domega/dt = tau - omega x (I * omega)
    domega = np.linalg.solve(I, tau - np.cross(omega, I @ omega))

    omega = omega + domega * dt
    theta = theta + omega * dt

hist_theta = np.array(hist_theta)
t = np.arange(n) * dt

plt.figure(figsize=(9, 4))
plt.plot(t, np.degrees(hist_theta), label=["roll", "pitch", "yaw"])
plt.xlabel("time (s)")
plt.ylabel("attitude (deg)")
plt.title("Free drift - no control torque")
plt.legend()
plt.grid(True)
plt.tight_layout()
plt.savefig("free_drift.png", dpi=150)
plt.show()

print("final attitude (deg):", np.degrees(hist_theta[-1]))
