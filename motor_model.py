
import numpy as np
import matplotlib.pyplot as plt
from scipy.integrate import solve_ivp

# ==========================================
# 1. DC Motor Parameters
# ==========================================
T_load = 0.05  # Load torque in N.m
R = 2.0
L = 0.5
Ke = 0.1
Kt = 0.1
J = 0.02
b = 0.2

print("DC Motor parameters loaded successfully!")


# ==========================================
# 2. State-Space Matrices (Motor Only)
# ==========================================

A = np.array([
    [-R/L, -Ke/L],
    [Kt/J, -b/J]
])

B = np.array([
    [1/L],
    [0]
])

C = np.array([[0, 1]])
D = np.array([[0]])

print("\nMotor State-Space Model:")
print("A =\n", A)
print("B =\n", B)
print("C =\n", C)
print("D =\n", D)


# ==========================================
# 3. PI Controller Settings
# ==========================================

setpoint = 2.0       # Desired speed (rad/s)

Kp = 2.0
Ki = 5.0
Kd = 0.3

V_min = 0.0
V_max = 12.0

print("\nPI Controller:")
print("Kp =", Kp)
print("Ki =", Ki)


# ==========================================
# 4. Simulation Settings
# ==========================================

t_start = 0.0
t_end = 30.0
time_step = 0.001

# Initial states:
# x[0] = Current
# x[1] = Angular velocity
# x[2] = Integral of error

x0 = [0.0, 0.0, 0.0]


# ==========================================
# 5. DC Motor + PI Controller Dynamics
# ==========================================


def motor_dynamics(t, x):

    current = x[0]
    speed = x[1]
    integral_error = x[2]

    # Calculate speed error
    error = setpoint - speed

    # Calculate angular acceleration
    d_speed_dt = (Kt * current - b * speed - T_load ) / J

    # PID Controller
    P = Kp * error
    I = Ki * integral_error
    D = -Kd * d_speed_dt

    V_raw = P + I + D

    # Voltage saturation
    V = np.clip(V_raw, V_min, V_max)

    # Anti-windup
    if (V_raw > V_max and error > 0) or \
       (V_raw < V_min and error < 0):
        d_integral_error = 0.0
    else:
        d_integral_error = error

    # Electrical equation
    di_dt = (V - R * current - Ke * speed) / L

    return [di_dt, d_speed_dt, d_integral_error]


# ==========================================
# 6. Run Simulation
# ==========================================

t_eval = np.arange(t_start, t_end, time_step)

solution = solve_ivp(
    motor_dynamics,
    [t_start, t_end],
    x0,
    t_eval=t_eval
)

if not solution.success:
    raise RuntimeError(solution.message)


# ==========================================
# 7. Extract Results
# ==========================================

time = solution.t

current = solution.y[0]
speed = solution.y[1]
integral_error = solution.y[2]

# Calculate PID controller voltage at each time point
error = setpoint - speed

d_speed_dt = (Kt * current - b * speed) / J

P = Kp * error
I = Ki * integral_error
D_term = -Kd * d_speed_dt

voltage_raw = P + I + D_term
voltage = np.clip(voltage_raw, V_min, V_max)

print("\nSimulation completed successfully!")

print("Final Current:", current[-1], "A")
print("Final Speed:", speed[-1], "rad/s")
print("Desired Speed:", setpoint, "rad/s")
print("Final Error:", error[-1], "rad/s")
print("Final Voltage:", voltage[-1], "V")


# ==========================================
# 8. Transfer Function Coefficients
# ==========================================

num = [Kt]

den = [
    L * J,
    L * b + R * J,
    R * b + Kt * Ke
]

print("\nMotor Transfer Function:")
print("Numerator:", num)
print("Denominator:", den)


# ==========================================
# 9. Calculate Motor Poles
# ==========================================

poles = np.roots(den)

print("\nMotor Poles:")
print(poles)


# ==========================================
# 10. Plot Motor Speed Response
# ==========================================

plt.figure(figsize=(10, 5))

plt.plot(time, speed, label="Motor Speed")
plt.axhline(
    y=setpoint,
    color="red",
    linestyle="--",
    label="Desired Speed"
)

plt.xlabel("Time (seconds)")
plt.ylabel("Angular Speed (rad/s)")
plt.title("DC Motor - PI Controller Response")

plt.grid(True)
plt.legend()
plt.tight_layout()


# ==========================================
# 11. Plot Controller Voltage
# ==========================================

plt.figure(figsize=(10, 5))

plt.plot(time, voltage, label="Control Voltage")

plt.xlabel("Time (seconds)")
plt.ylabel("Voltage (V)")
plt.title("PI Controller Output")

plt.grid(True)
plt.legend()
plt.tight_layout()

plt.show()

final_speed = speed[-1]

t_10 = time[np.where(speed >= 0.1 * final_speed)[0][0]]
t_90 = time[np.where(speed >= 0.9 * final_speed)[0][0]]

rise_time = t_90 - t_10

print("Final Speed:", final_speed)
print("10% Time:", t_10)
print("90% Time:", t_90)
print("Rise Time:", rise_time)

peak_speed = np.max(speed)

overshoot = ((peak_speed - final_speed) / final_speed) * 100

print("Peak Speed:", peak_speed)
print("Overshoot:", overshoot, "%")

lower_limit = 0.98 * final_speed
upper_limit = 1.02 * final_speed

outside_band = np.where(
    (speed < lower_limit) | (speed > upper_limit)
)[0]

if len(outside_band) == 0:
    settling_time = 0
else:
    last_outside_index = outside_band[-1]
    settling_time = time[last_outside_index + 1]

print("Lower Limit:", lower_limit)
print("Upper Limit:", upper_limit)
print("Settling Time:", settling_time)

setpoint = 2.0

steady_state_error = setpoint - final_speed

print("Setpoint:", setpoint)
print("Steady-State Error:", steady_state_error)
print("Absolute Error:", abs(steady_state_error))

print("\nPID Controller:")
print("Kp =", Kp)
print("Ki =", Ki)
print("Kd =", Kd)