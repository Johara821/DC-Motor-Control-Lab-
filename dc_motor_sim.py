import time
import math
import json
import struct
import csv
from datetime import datetime, timezone
from pathlib import Path
from pymodbus.client import ModbusTcpClient

# =================================
# OpenPLC Configuration
# =================================

PLC_IP = "192.168.208.1"
PLC_PORT = 502

MOTOR_COIL = 0

# PID output: %MD4 = Holding Registers 8-9
PID_OUTPUT_REGISTER = 8

# PID settings: Holding Registers 10-17
# 10-11 = Speed Setpoint
# 12-13 = Kp
# 14-15 = Ki
# 16-17 = Kd
PID_SETTINGS_REGISTER = 10
PID_SETTINGS_COUNT = 8
SETTINGS_READ_INTERVAL = 0.5

# Existing measurement registers
RPM_REGISTER = 0
CURRENT_REGISTER = 2
VOLTAGE_REGISTER = 4

# Shared load file
LOAD_FILE = Path(__file__).resolve().with_name("dc_motor_load.json")

# CSV data log
LOG_FILE = Path(__file__).resolve().with_name("dc_motor_log.csv")

# =================================
# DC Motor Parameters
# =================================

V_SUPPLY = 12.0
R = 2.0
L = 0.5
KE = 0.05
KT = 0.05
J = 0.01
B = 0.001

# Simulation settings
dt = 0.01
PRINT_INTERVAL = 1.0

# Initial conditions
current = 0.0
speed = 0.0

last_load = None
last_print_time = 0.0
last_settings_read = 0.0

# Cached PID settings (updated from PLC)
speed_setpoint = 0.0
kp = 0.0
ki = 0.0
kd = 0.0

# Session timing
session_start_monotonic = time.monotonic()
session_id = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")


# =================================
# Conversion Functions
# =================================

def float_to_registers(value):
    return list(struct.unpack(">HH", struct.pack(">f", float(value))))


def registers_to_float(registers):
    if len(registers) < 2:
        raise ValueError("Two registers are required")

    return struct.unpack(
        ">f",
        struct.pack(">HH", registers[0], registers[1])
    )[0]


def read_pid_output(client):
    """Read PID voltage command from PLC."""

    result = client.read_holding_registers(
        address=PID_OUTPUT_REGISTER,
        count=2
    )

    if result.isError():
        raise RuntimeError(f"PID output read error: {result}")

    voltage = registers_to_float(result.registers)

    if not math.isfinite(voltage):
        raise ValueError("Invalid PID output value")

    return max(0.0, min(voltage, V_SUPPLY))


def read_pid_settings(client):
    """Read setpoint and PID gains from PLC registers 10-17."""

    result = client.read_holding_registers(
        address=PID_SETTINGS_REGISTER,
        count=PID_SETTINGS_COUNT
    )

    if result.isError():
        raise RuntimeError(f"PID settings read error: {result}")

    regs = result.registers
    if len(regs) < PID_SETTINGS_COUNT:
        raise ValueError("Incomplete PID settings register response")

    values = [
        registers_to_float(regs[0:2]),
        registers_to_float(regs[2:4]),
        registers_to_float(regs[4:6]),
        registers_to_float(regs[6:8]),
    ]

    if not all(math.isfinite(value) for value in values):
        raise ValueError("Invalid PID setting received from PLC")

    return values


def read_load_torque():
    """Read load torque from Dashboard shared file."""

    try:
        with LOAD_FILE.open("r", encoding="utf-8") as file:
            data = json.load(file)

        value = float(data.get("load_torque", 0.0))

        if not math.isfinite(value):
            return 0.0

        return max(0.0, min(value, 0.30))

    except (OSError, ValueError, TypeError, json.JSONDecodeError):
        return 0.0


def open_log_file():
    """Open CSV in append mode and write a header if it is new/empty."""

    needs_header = not LOG_FILE.exists() or LOG_FILE.stat().st_size == 0
    file = LOG_FILE.open("a", newline="", encoding="utf-8")

    fieldnames = [
        "session_id",
        "timestamp_utc",
        "elapsed_s",
        "motor_on",
        "speed_setpoint_rpm",
        "actual_speed_rpm",
        "speed_error_rpm",
        "pid_output_v",
        "applied_voltage_v",
        "current_a",
        "load_torque_nm",
        "kp",
        "ki",
        "kd",
    ]

    writer = csv.DictWriter(file, fieldnames=fieldnames)

    if needs_header:
        writer.writeheader()
        file.flush()

    return file, writer


# =================================
# Motor Simulation
# =================================

def simulate_motor(motor_on, pid_voltage, load_torque):
    global current, speed

    # Apply PLC PID output only when motor is enabled
    voltage = (
        max(0.0, min(pid_voltage, V_SUPPLY))
        if motor_on
        else 0.0
    )

    # Electrical equation
    di = (voltage - R * current - KE * speed) / L
    current += di * dt

    # Mechanical equation
    motor_torque = KT * current

    if motor_on:
        net_torque = motor_torque - B * speed - load_torque
    else:
        net_torque = motor_torque - B * speed

    dw = net_torque / J
    speed += dw * dt

    # Prevent reverse rotation
    if speed < 0:
        speed = 0.0

    rpm = speed * 60.0 / (2.0 * math.pi)

    return voltage, current, rpm


# =================================
# Main Program
# =================================

print("Connecting to OpenPLC...", flush=True)

client = ModbusTcpClient(
    PLC_IP,
    port=PLC_PORT,
    timeout=3
)

if not client.connect():
    print("Could not connect to OpenPLC!", flush=True)
    raise SystemExit(1)

print("Connected to OpenPLC.", flush=True)
print("DC Motor simulation started.", flush=True)
print(f"Load input file: {LOAD_FILE}", flush=True)
print(f"PID output register: {PID_OUTPUT_REGISTER}", flush=True)
print(f"PID settings registers: {PID_SETTINGS_REGISTER}-{PID_SETTINGS_REGISTER + PID_SETTINGS_COUNT - 1}", flush=True)
print(f"CSV log file: {LOG_FILE}", flush=True)

log_file = None

try:
    log_file, log_writer = open_log_file()

    while True:

        # Read Motor_Run from OpenPLC
        motor_result = client.read_coils(
            address=MOTOR_COIL,
            count=1
        )

        if motor_result.isError():
            print("Motor status read error:", motor_result, flush=True)
            time.sleep(0.5)
            continue

        motor_on = bool(motor_result.bits[0])

        # Read PID output from OpenPLC
        try:
            pid_voltage = read_pid_output(client)

        except (RuntimeError, ValueError, IndexError) as error:
            print(f"PID read error: {error}", flush=True)
            time.sleep(0.1)
            continue

        # Refresh setpoint and gains periodically
        now = time.monotonic()
        if now - last_settings_read >= SETTINGS_READ_INTERVAL:
            try:
                speed_setpoint, kp, ki, kd = read_pid_settings(client)
                last_settings_read = now
            except (RuntimeError, ValueError, IndexError) as error:
                print(f"PID settings read warning: {error}", flush=True)

        # Read load from Dashboard shared file
        load_torque = read_load_torque()

        # Simulate motor using PLC PID voltage
        voltage, current, rpm = simulate_motor(
            motor_on,
            pid_voltage,
            load_torque
        )

        # Write RPM, Current and Voltage to PLC
        registers = (
            float_to_registers(rpm)
            + float_to_registers(current)
            + float_to_registers(voltage)
        )

        write_result = client.write_registers(
            address=RPM_REGISTER,
            values=registers
        )

        if write_result.isError():
            print("Measurement write error:", write_result, flush=True)

        # Log each simulation sample to CSV
        elapsed = time.monotonic() - session_start_monotonic
        log_writer.writerow({
            "session_id": session_id,
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "elapsed_s": round(elapsed, 4),
            "motor_on": int(motor_on),
            "speed_setpoint_rpm": round(speed_setpoint, 4),
            "actual_speed_rpm": round(rpm, 4),
            "speed_error_rpm": round(speed_setpoint - rpm, 4),
            "pid_output_v": round(pid_voltage, 4),
            "applied_voltage_v": round(voltage, 4),
            "current_a": round(current, 4),
            "load_torque_nm": round(load_torque, 4),
            "kp": round(kp, 6),
            "ki": round(ki, 6),
            "kd": round(kd, 6),
        })
        log_file.flush()

        # Print when load changes or every second
        now = time.monotonic()
        load_changed = (
            last_load is None
            or abs(load_torque - last_load) > 0.0001
        )

        if load_changed or now - last_print_time >= PRINT_INTERVAL:
            print(
                f"Motor: {'ON' if motor_on else 'OFF'} | "
                f"Setpoint: {speed_setpoint:.1f} RPM | "
                f"PID Output: {pid_voltage:.2f} V | "
                f"Applied Voltage: {voltage:.2f} V | "
                f"Load: {load_torque:.3f} Nm | "
                f"Current: {current:.2f} A | "
                f"Speed: {rpm:.2f} RPM",
                flush=True
            )

            last_load = load_torque
            last_print_time = now

        time.sleep(dt)

except KeyboardInterrupt:
    print("\nSimulation stopped.", flush=True)

finally:
    if log_file is not None:
        log_file.close()

    client.close()
    print("CSV log file closed.", flush=True)
    print("OpenPLC connection closed.", flush=True)
