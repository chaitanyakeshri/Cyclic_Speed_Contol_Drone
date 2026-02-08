"""
coaxial_cyclic_sim.py

Simple physics + control simulator:
 - 2 coaxial single-blade rotors (counter-rotating)
 - azimuth θ1, θ2 tracked; cyclic modulation of rotor speed within revolution
 - states: z, vz, roll φ, pitch θp, p, q (body rates), ω1, ω2, θ1, θ2
 - controllers:
    * Outer: altitude PID -> total thrust
             attitude (roll/pitch) PID -> desired roll/pitch moments -> cyclic amplitude commands
    * Inner: rotor speed PID to track ω_des(θ) = ω_mean + cyclic_amp * cos(θ - phase)
Note: physics intentionally simplified for clarity; tune gains for your vehicle.
"""
import numpy as np
import matplotlib.pyplot as plt

# -----------------------
# Parameters
# -----------------------
m = 1.2           # kg
g = 9.81
Ixx = 0.02        # kg·m^2 (roll)
Iyy = 0.02        # kg·m^2 (pitch)
arm = 0.2         # rotor arm [m] (distance producing roll/pitch moment)
I_r = 0.002       # rotor inertia
b = 0.0008        # rotor drag coef
k_T = 1e-4        # thrust constant: Thrust ≈ k_T * ω^2
dt = 0.001
Tfinal = 6.0

# Controller gains (tune)
# Altitude PID
Kp_z, Ki_z, Kd_z = 8.0, 3.0, 4.0
# Attitude PID (roll/pitch)
Kp_phi, Ki_phi, Kd_phi = 40.0, 1.0, 6.0
Kp_theta, Ki_theta, Kd_theta = 40.0, 1.0, 6.0
# Rotor speed inner PID
Kp_w, Ki_w, Kd_w = 0.005, 0.002, 0.0005

# Cyclic mapping gains: maps demanded moment -> cyclic amplitude (dimensionless)
K_cyc_roll = 0.5   # adjust to get reasonable lateral force per cyclic amp
K_cyc_pitch = 0.5

# Limits
omega_max = 800.0
omega_min = 0.0
cyc_max = 0.4     # fractional modulation of mean ω (±)

# Desired setpoints
z_ref = 1.0
phi_ref = 0.0
theta_ref = 0.0

# -----------------------
# State initialization
# -----------------------
z = 0.0
vz = 0.0
phi = 0.0       # roll
theta_p = 0.0   # pitch
p = 0.0         # roll rate
q = 0.0         # pitch rate

omega1 = 0.0
omega2 = 0.0
theta1 = 0.0
theta2 = np.pi  # counter-rotating blades offset by pi

x = 0.0
y = 0.0
vx = 0.0
vy = 0.0
r = 0.0       # yaw rate
psi = 0.0     # yaw angle
x_hist = []
y_hist = []
vx_hist = []
vy_hist = []
r_hist = []
psi_hist = []


# integrators for PIDs
int_z = 0.0
prev_z_err = 0.0
int_phi, prev_phi_err = 0.0, 0.0
int_theta, prev_theta_err = 0.0, 0.0
int_w1, prev_w1_err = 0.0, 0.0
int_w2, prev_w2_err = 0.0, 0.0

# storage
time = []
z_hist = []
phi_hist = []
theta_hist = []
omega1_hist = []
omega2_hist = []
theta1_hist = []
theta2_hist = []
Fx_hist = []
Fy_hist = []
Fz_hist = []

Mx_hist = []
My_hist = []
Mz_hist = []


# Helper: rotor thrust with cyclic modulation
def rotor_thrust(omega, cyc_amp, cyc_phase, azimuth):
    """
    simple model: instantaneous local modulation of omega:
      omega_inst = omega * (1 + cyc_amp * cos(azimuth - cyc_phase))
    thrust = k_T * omega_inst^2
    """
    omega_inst = omega * (1.0 + cyc_amp * np.cos(azimuth - cyc_phase))
    omega_inst = max(0.0, omega_inst)
    return k_T * omega_inst**2, omega_inst

# -----------------------
# Encoder model parameters
# -----------------------
encoder_sigma = 0.01         # rad
encoder_resolution = 1024
encoder_quant = 2*np.pi/encoder_resolution
encoder_delay_steps = 2
theta1_buffer = [theta1]*encoder_delay_steps
theta2_buffer = [theta2]*encoder_delay_steps

# -----------------------
# Simulation loop (balanced rotors)
# -----------------------
for t in np.arange(0.0, Tfinal, dt):
    # ----- Outer loop: altitude controller -----
    z_err = z_ref - z
    int_z += z_err * dt
    dz_err = (z_err - prev_z_err) / dt
    prev_z_err = z_err
    F_total_des = m*(g + Kp_z*z_err + Ki_z*int_z + Kd_z*dz_err)

    # ----- Attitude controllers -----
    phi_err = phi_ref - phi
    int_phi += phi_err * dt
    dphi_err = (phi_err - prev_phi_err)/dt
    prev_phi_err = phi_err
    Mx_des = Ixx*(Kp_phi*phi_err + Ki_phi*int_phi + Kd_phi*dphi_err)

    theta_err = theta_ref - theta_p
    int_theta += theta_err * dt
    dtheta_err = (theta_err - prev_theta_err)/dt
    prev_theta_err = theta_err
    My_des = Iyy*(Kp_theta*theta_err + Ki_theta*int_theta + Kd_theta*dtheta_err)

    # ----- Map desired thrust + moments -> rotor commands -----
    F1_mean = F_total_des/2.0
    F2_mean = F_total_des/2.0
    omega1_mean = np.sqrt(max(F1_mean, 0.0)/k_T)
    omega2_mean = np.sqrt(max(F2_mean, 0.0)/k_T)

    cyc_amp_roll = np.clip(K_cyc_roll * (Mx_des/(m*g*arm + 1e-6)), -cyc_max, cyc_max)
    cyc_amp_pitch = np.clip(K_cyc_pitch * (My_des/(m*g*arm + 1e-6)), -cyc_max, cyc_max)
    cyc1_amp = np.clip(cyc_amp_roll + cyc_amp_pitch, -cyc_max, cyc_max)
    cyc2_amp = np.clip(cyc_amp_roll + cyc_amp_pitch, -cyc_max, cyc_max)
    cyc1_phase = 0.0
    cyc2_phase = 0.0
    omega1_des_mean = np.clip(omega1_mean, omega_min, omega_max)
    omega2_des_mean = np.clip(omega2_mean, omega_min, omega_max)

    # ----- Inner loop: rotor speed PID -----
    w1_err = omega1_des_mean - omega1
    int_w1 += w1_err * dt
    dw1_err = (w1_err - prev_w1_err)/dt
    prev_w1_err = w1_err
    tau_m1 = Kp_w*w1_err + Ki_w*int_w1 + Kd_w*dw1_err

    w2_err = omega2_des_mean - omega2
    int_w2 += w2_err * dt
    dw2_err = (w2_err - prev_w2_err)/dt
    prev_w2_err = w2_err
    tau_m2 = Kp_w*w2_err + Ki_w*int_w2 + Kd_w*dw2_err

    # ----- Rotor dynamics -----
    domega1 = (tau_m1 - b*omega1)/I_r
    domega2 = (tau_m2 - b*omega2)/I_r
    omega1 += domega1 * dt
    omega2 += domega2 * dt

    # update true azimuths
    theta1 += omega1 * dt
    theta2 += omega2 * dt
    theta1 = (theta1 + 2*np.pi) % (2*np.pi)
    theta2 = (theta2 + 2*np.pi) % (2*np.pi)

    # ----- Encoder feedback -----
    theta1_meas = theta1_buffer.pop(0)
    theta2_meas = theta2_buffer.pop(0)
    theta1_meas += np.random.normal(0, encoder_sigma)
    theta2_meas += np.random.normal(0, encoder_sigma)
    theta1_meas = np.round(theta1_meas/encoder_quant)*encoder_quant
    theta2_meas = np.round(theta2_meas/encoder_quant)*encoder_quant
    theta1_buffer.append(theta1)
    theta2_buffer.append(theta2)

    # ----- Instantaneous thrusts using measured azimuth -----
    L1, omega1_inst = rotor_thrust(omega1, cyc1_amp, cyc1_phase, theta1_meas)
    L2, omega2_inst = rotor_thrust(omega2, cyc2_amp, cyc2_phase, theta2_meas)

    # ----- Compute body-frame forces/moments (balanced single-blade rotors) -----
    # Only cyclic-modulated thrust contributes; rotor mass is balanced by counterweight
    Fx = (L1 - L2) * np.sin((theta1_meas + theta2_meas)/2)   # lateral
    Fy = (L1 - L2) * np.cos((theta1_meas + theta2_meas)/2)   # longitudinal
    Fz = L1 + L2

    # Linear accelerations
    ax = Fx / m
    ay = Fy / m
    az = (Fz - m*g) / m
    vx += ax * dt
    vy += ay * dt
    vz += az * dt
    x += vx * dt
    y += vy * dt
    z += vz * dt

    # ----- Compute body-frame moments -----
    Mx = arm * Fy   # roll
    My = arm * Fx   # pitch
    Mz = b * (omega1**2 - omega2**2)  # yaw

    # Angular accelerations
    dp = Mx / Ixx
    dq = My / Iyy
    dr = Mz / (Ixx + Iyy)   # simple approx
    p += dp * dt
    q += dq * dt
    r += dr * dt

    # Update Euler angles (small angle approx)
    phi += p * dt
    theta_p += q * dt
    psi += r * dt

    # ----- Save histories -----
    time.append(t)
    z_hist.append(z)
    phi_hist.append(phi)
    theta_hist.append(theta_p)
    omega1_hist.append(omega1)
    omega2_hist.append(omega2)
    theta1_hist.append(theta1)
    theta2_hist.append(theta2)
    x_hist.append(x)
    y_hist.append(y)
    vx_hist.append(vx)
    vy_hist.append(vy)
    r_hist.append(r)
    psi_hist.append(psi)

    Fx_hist.append(Fx)
    Fy_hist.append(Fy)
    Fz_hist.append(Fz)
    Mx_hist.append(Mx)
    My_hist.append(My)
    Mz_hist.append(Mz)




# ----- Moving average per multiple rotor revolutions -----
omega_avg = np.mean(omega1_hist + omega2_hist)/2
rotor_period = 2*np.pi / omega_avg
window = max(1, int(3 * rotor_period / dt))  # 3 revolutions
window = window if window % 2 == 1 else window + 1

Fx_avg = np.convolve(Fx_hist, np.ones(window)/window, mode='same')
Fy_avg = np.convolve(Fy_hist, np.ones(window)/window, mode='same')
Fz_avg = np.convolve(Fz_hist, np.ones(window)/window, mode='same')

Mx_avg = np.convolve(Mx_hist, np.ones(window)/window, mode='same')
My_avg = np.convolve(My_hist, np.ones(window)/window, mode='same')
Mz_avg = np.convolve(Mz_hist, np.ones(window)/window, mode='same')




# -----------------------
# PLOTS
# -----------------------
plt.figure(figsize=(10,10))

plt.subplot(4,1,1)
plt.plot(time, z_hist); plt.axhline(z_ref, color='r', ls='--')
plt.ylabel('Altitude (m)'); plt.grid()

plt.subplot(4,1,2)
plt.plot(time, phi_hist, label='roll φ'); plt.plot(time, theta_hist, label='pitch θ')
plt.ylabel('rad'); plt.legend(); plt.grid()

plt.subplot(4,1,3)
plt.plot(time, omega1_hist, label='ω1'); plt.plot(time, omega2_hist, label='ω2')
plt.ylabel('rad/s'); plt.legend(); plt.grid()

plt.subplot(4,1,4)
plt.plot(time, theta1_hist, label='θ1'); plt.plot(time, theta2_hist, label='θ2')
plt.ylabel('azimuth rad'); plt.xlabel('time (s)'); plt.legend(); plt.grid()

plt.tight_layout()
plt.show()
import matplotlib.pyplot as plt

plt.figure(figsize=(14,10))

# ---------- Forces ----------
plt.subplot(2,1,1)
plt.plot(time, Fx_hist, color='tab:blue', alpha=0.4, label='Fx (instantaneous)')
plt.plot(time, Fy_hist, color='tab:orange', alpha=0.4, label='Fy (instantaneous)')
plt.plot(time, Fz_hist, color='tab:green', alpha=0.4, label='Fz (instantaneous)')

plt.plot(time, Fx_avg, color='tab:blue', lw=2, label='Fx (averaged)')
plt.plot(time, Fy_avg, color='tab:orange', lw=2, label='Fy (averaged)')
plt.plot(time, Fz_avg, color='tab:green', lw=2, label='Fz (averaged)')

plt.ylabel('Force (N)')
plt.xlabel('Time (s)')
plt.title('Body-frame Forces: Instantaneous vs Averaged')
plt.legend()
plt.grid(True)

# ---------- Moments ----------
plt.subplot(2,1,2)
plt.plot(time, Mx_hist, color='tab:blue', alpha=0.4, label='Mx (roll) instant')
plt.plot(time, My_hist, color='tab:orange', alpha=0.4, label='My (pitch) instant')
plt.plot(time, Mz_hist, color='tab:green', alpha=0.4, label='Mz (yaw) instant')

plt.plot(time, Mx_avg, color='tab:blue', lw=2, label='Mx (averaged)')
plt.plot(time, My_avg, color='tab:orange', lw=2, label='My (averaged)')
plt.plot(time, Mz_avg, color='tab:green', lw=2, label='Mz (averaged)')

plt.ylabel('Moment (N·m)')
plt.xlabel('Time (s)')
plt.title('Body-frame Moments: Instantaneous vs Averaged')
plt.legend()
plt.grid(True)

plt.tight_layout()
plt.show()
