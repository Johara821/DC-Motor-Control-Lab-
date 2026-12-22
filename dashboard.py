import time
import struct
import json
import math
import os
from pathlib import Path
from collections import deque

import pandas as pd
import streamlit as st
from pymodbus.client import ModbusTcpClient

# =================================
# Dashboard Configuration
# =================================

st.set_page_config(
    page_title="DC Motor PID Dashboard",
    page_icon="⚙️",
    layout="wide"
)

st.title("⚙️ DC Motor PID Control Dashboard")
st.caption("OpenPLC Runtime | Modbus TCP | Closed-Loop PID Control")

PLC_IP = "192.168.208.1"
PLC_PORT = 502

UPDATE_INTERVAL = 0.5

# Coils
MOTOR_COIL = 0
FAULT_COIL = 2
RESET_COIL = 3

# Holding Registers
RPM_REGISTER = 0
PID_OUTPUT_REGISTER = 8
PID_SETTINGS_REGISTER = 10

# Shared files
BASE_DIR = Path(__file__).resolve().parent
LOAD_FILE = BASE_DIR / "dc_motor_load.json"
LOG_FILE = BASE_DIR / "dc_motor_log.csv"

# =================================
# Session State
# =================================

if "times" not in st.session_state:
    st.session_state.times = deque(maxlen=100)
    st.session_state.speeds = deque(maxlen=100)
    st.session_state.currents = deque(maxlen=100)
    st.session_state.start_time = time.time()

if "load_torque" not in st.session_state:
    st.session_state.load_torque = 0.020

# PID defaults
if "speed_setpoint" not in st.session_state:
    st.session_state.speed_setpoint = 300.0

if "pid_kp" not in st.session_state:
    st.session_state.pid_kp = 0.01

if "pid_ki" not in st.session_state:
    st.session_state.pid_ki = 0.02

if "pid_kd" not in st.session_state:
    st.session_state.pid_kd = 0.0


# =================================
# Float Conversion
# =================================

def float_to_registers(value):
    value = float(value)

    if not math.isfinite(value):
        raise ValueError("Invalid PID setting")

    return list(struct.unpack(">HH", struct.pack(">f", value)))


def registers_to_float(registers):
    if len(registers) < 2:
        raise ValueError("Two registers are required")

    return struct.unpack(
        ">f",
        struct.pack(">HH", registers[0], registers[1])
    )[0]


# =================================
# Load Communication
# =================================

def write_load_file(value):
    """Write load atomically for motor simulation."""
    temporary_file = LOAD_FILE.with_name("dc_motor_load.tmp")
    data = {"load_torque": float(value)}

    with temporary_file.open("w", encoding="utf-8") as file:
        json.dump(data, file)

    os.replace(temporary_file, LOAD_FILE)


def read_load_file():
    try:
        with LOAD_FILE.open("r", encoding="utf-8") as file:
            data = json.load(file)

        value = float(data.get("load_torque", 0.0))

        if not math.isfinite(value):
            return 0.0

        return max(0.0, min(value, 0.30))

    except (OSError, ValueError, TypeError, json.JSONDecodeError):
        return 0.0


# =================================
# CSV Logging / PID Analysis
# =================================

def load_log_file():
    """Load the simulator CSV log without interrupting live control."""
    if not LOG_FILE.exists():
        return None, f"Log file not found: {LOG_FILE.name}"

    try:
        if LOG_FILE.stat().st_size == 0:
            return None, "CSV log file is empty."

        frame = pd.read_csv(LOG_FILE)

        if frame.empty:
            return None, "CSV log file has no records."

        # Normalize column names for tolerant matching.
        frame.columns = [
            str(column).strip().lower().replace(" ", "_")
            for column in frame.columns
        ]

        aliases = {
            "time": ["timestamp", "time", "datetime", "utc_timestamp"],
            "elapsed_s": ["elapsed_s", "elapsed", "time_s", "simulation_time_s"],
            "session_id": ["session_id", "session", "run_id"],
            "motor_on": ["motor_on", "motor_status", "motor_run"],
            "setpoint": ["speed_setpoint", "setpoint", "target_speed", "setpoint_rpm"],
            "rpm": ["rpm", "speed", "actual_speed", "motor_speed"],
            "pid_output": ["pid_output", "pid_output_v", "controller_output"],
            "voltage": ["applied_voltage", "voltage", "motor_voltage"],
            "current": ["current", "motor_current", "current_a"],
            "load": ["load_torque", "load", "load_nm"],
            "kp": ["kp", "pid_kp"],
            "ki": ["ki", "pid_ki"],
            "kd": ["kd", "pid_kd"],
        }

        for standard_name, candidates in aliases.items():
            if standard_name not in frame.columns:
                for candidate in candidates:
                    if candidate in frame.columns:
                        frame[standard_name] = frame[candidate]
                        break

        required = ["rpm"]
        missing = [column for column in required if column not in frame.columns]
        if missing:
            return None, (
                "CSV is readable, but it does not contain a speed column "
                "(expected rpm or actual_speed)."
            )

        numeric_columns = [
            "elapsed_s", "setpoint", "rpm", "pid_output", "voltage",
            "current", "load", "kp", "ki", "kd"
        ]
        for column in numeric_columns:
            if column in frame.columns:
                frame[column] = pd.to_numeric(frame[column], errors="coerce")

        if "motor_on" in frame.columns:
            if frame["motor_on"].dtype == object:
                frame["motor_on"] = (
                    frame["motor_on"].astype(str).str.strip().str.lower()
                    .isin(["1", "true", "on", "yes", "running"])
                )
            else:
                frame["motor_on"] = frame["motor_on"].fillna(0).astype(bool)

        if "time" in frame.columns:
            parsed_time = pd.to_datetime(frame["time"], errors="coerce", utc=True)
            if parsed_time.notna().any():
                frame["time_label"] = parsed_time.dt.strftime("%H:%M:%S")
            else:
                frame["time_label"] = range(len(frame))
        elif "elapsed_s" in frame.columns:
            frame["time_label"] = frame["elapsed_s"]
        else:
            frame["time_label"] = range(len(frame))

        return frame, None

    except (OSError, ValueError, pd.errors.ParserError, UnicodeDecodeError) as error:
        return None, f"Could not read CSV log: {error}"


def calculate_step_metrics(data):
    """
    Estimate step-response metrics for the most recent meaningful setpoint step.
    Metrics are estimates from logged samples, not formal certification results.
    """
    if data.empty or "setpoint" not in data.columns:
        return None, "Setpoint column is missing from the CSV log."

    data = data.dropna(subset=["rpm", "setpoint"]).copy()
    if "motor_on" in data.columns:
        data = data[data["motor_on"]]

    if len(data) < 5:
        return None, "Not enough running samples to calculate response metrics."

    data = data.reset_index(drop=True)
    setpoints = data["setpoint"].astype(float)
    changes = setpoints.diff().abs().fillna(0.0)

    # Ignore tiny variations/noise and select the latest setpoint step.
    step_indices = changes[changes > 1.0].index.tolist()
    if step_indices:
        start_index = step_indices[-1]
        old_setpoint = float(setpoints.iloc[start_index - 1])
        target = float(setpoints.iloc[start_index])
        segment = data.iloc[start_index:].reset_index(drop=True)
    else:
        target = float(setpoints.iloc[-1])
        old_setpoint = 0.0
        segment = data.copy()

    if len(segment) < 5:
        return None, "The latest setpoint step has too few samples."

    speed = segment["rpm"].astype(float).reset_index(drop=True)

    if "elapsed_s" in segment.columns and segment["elapsed_s"].notna().all():
        t = segment["elapsed_s"].astype(float).reset_index(drop=True)
        t = t - float(t.iloc[0])
    elif "time" in segment.columns:
        parsed = pd.to_datetime(segment["time"], errors="coerce", utc=True)
        if parsed.notna().all():
            t = (parsed - parsed.iloc[0]).dt.total_seconds().reset_index(drop=True)
        else:
            t = pd.Series(range(len(segment)), dtype=float) * UPDATE_INTERVAL
    else:
        t = pd.Series(range(len(segment)), dtype=float) * UPDATE_INTERVAL

    if target <= 0:
        return None, "Setpoint must be greater than zero for step metrics."

    # For a setpoint step, use the change magnitude to estimate overshoot.
    step_amplitude = abs(target - old_setpoint)
    if step_amplitude < 1.0:
        step_amplitude = max(abs(target), 1.0)

    direction = 1.0 if target >= old_setpoint else -1.0
    normalized_response = (speed - old_setpoint) * direction

    reached_10 = normalized_response >= 0.10 * step_amplitude
    reached_90 = normalized_response >= 0.90 * step_amplitude

    def first_time(mask):
        indices = mask[mask].index
        return float(t.iloc[int(indices[0])]) if len(indices) else None

    t10 = first_time(reached_10)
    t90 = first_time(reached_90)
    rise_time = (t90 - t10) if t10 is not None and t90 is not None and t90 >= t10 else None

    final_window_count = max(3, int(math.ceil(len(speed) * 0.10)))
    steady_speed = float(speed.tail(final_window_count).mean())
    steady_error = target - steady_speed

    peak_speed = float(speed.max()) if direction > 0 else float(speed.min())
    overshoot = max(0.0, (peak_speed - target) * direction)
    overshoot_pct = (overshoot / step_amplitude) * 100.0

    # 2% settling band around target; find first point after which all samples stay inside.
    band = max(abs(target) * 0.02, 1.0)
    within_band = (speed - target).abs() <= band
    settling_time = None
    for index in range(len(within_band)):
        if bool(within_band.iloc[index]) and bool(within_band.iloc[index:].all()):
            settling_time = float(t.iloc[index])
            break

    metrics = {
        "rise_time": rise_time,
        "settling_time": settling_time,
        "overshoot_pct": overshoot_pct,
        "steady_error": steady_error,
        "steady_speed": steady_speed,
        "target": target,
        "sample_count": len(segment),
    }
    return metrics, None


def render_log_analysis():
    st.subheader("🧪 PID Performance Analysis")
    st.caption(
        "Analysis is read-only. It does not write to the PLC or change the live controller."
    )

    frame, error = load_log_file()

    if error:
        st.info(
            f"{error} Start the logging-enabled motor simulator and confirm "
            f"that it creates `{LOG_FILE.name}` in the project folder."
        )
        return

    if frame is None:
        st.info("No CSV data is available yet.")
        return

    # Session selection, when the logger provides session_id.
    if "session_id" in frame.columns:
        sessions = frame["session_id"].dropna().astype(str).unique().tolist()
        if sessions:
            selected_session = st.selectbox(
                "Select logging session",
                options=sessions,
                index=len(sessions) - 1
            )
            frame = frame[frame["session_id"].astype(str) == selected_session].copy()

    st.caption(f"Log file: `{LOG_FILE.name}` · Samples: {len(frame):,}")

    metrics, metric_error = calculate_step_metrics(frame)
    if metrics:
        st.markdown("**Estimated step-response metrics**")
        m1, m2, m3, m4 = st.columns(4)
        m1.metric(
            "Rise Time (10–90%)",
            f"{metrics['rise_time']:.2f} s" if metrics["rise_time"] is not None else "N/A"
        )
        m2.metric(
            "Settling Time (±2%)",
            f"{metrics['settling_time']:.2f} s" if metrics["settling_time"] is not None else "Not settled"
        )
        m3.metric("Overshoot", f"{metrics['overshoot_pct']:.2f}%")
        m4.metric("Steady-State Error", f"{metrics['steady_error']:.2f} RPM")

        st.caption(
            f"Target: {metrics['target']:.1f} RPM · "
            f"Mean final speed: {metrics['steady_speed']:.1f} RPM · "
            f"Samples used: {metrics['sample_count']:,}"
        )
    else:
        st.info(metric_error)

    # Build chart data only from columns actually present in the CSV.
    chart_columns = {}
    if "setpoint" in frame.columns:
        chart_columns["Speed Setpoint (RPM)"] = frame["setpoint"]
    chart_columns["Actual Speed (RPM)"] = frame["rpm"]
    if "pid_output" in frame.columns:
        chart_columns["PID Output (V)"] = frame["pid_output"]
    if "voltage" in frame.columns:
        chart_columns["Applied Voltage (V)"] = frame["voltage"]
    if "load" in frame.columns:
        chart_columns["Load Torque (Nm)"] = frame["load"]

    st.markdown("**Logged trends**")
    chart_frame = pd.DataFrame(chart_columns)
    if "elapsed_s" in frame.columns and frame["elapsed_s"].notna().any():
        chart_frame.index = frame["elapsed_s"]
        chart_frame.index.name = "Elapsed time (s)"
    elif "time_label" in frame.columns:
        chart_frame.index = frame["time_label"]
        chart_frame.index.name = "Time"
    st.line_chart(chart_frame)

    current_columns = {}
    if "current" in frame.columns:
        current_columns["Current (A)"] = frame["current"]
    if "kp" in frame.columns:
        current_columns["Kp"] = frame["kp"]
    if "ki" in frame.columns:
        current_columns["Ki"] = frame["ki"]
    if "kd" in frame.columns:
        current_columns["Kd"] = frame["kd"]

    if current_columns:
        st.markdown("**Current and PID tuning parameters**")
        st.line_chart(pd.DataFrame(current_columns))

    with st.expander("View latest CSV records"):
        st.dataframe(frame.tail(100), use_container_width=True)

    csv_bytes = frame.to_csv(index=False).encode("utf-8")
    st.download_button(
        "⬇️ Download selected session as CSV",
        data=csv_bytes,
        file_name="dc_motor_selected_session.csv",
        mime="text/csv"
    )


# =================================
# PID Settings
# =================================

st.subheader("🎛️ PID Controller Settings")

pid_col1, pid_col2, pid_col3, pid_col4 = st.columns(4)

with pid_col1:
    speed_setpoint = st.number_input(
        "Speed Setpoint (RPM)",
        min_value=0.0,
        max_value=2000.0,
        step=10.0,
        key="speed_setpoint"
    )

with pid_col2:
    kp = st.number_input(
        "Kp",
        min_value=0.0,
        step=0.001,
        format="%.4f",
        key="pid_kp"
    )

with pid_col3:
    ki = st.number_input(
        "Ki",
        min_value=0.0,
        step=0.001,
        format="%.4f",
        key="pid_ki"
    )

with pid_col4:
    kd = st.number_input(
        "Kd",
        min_value=0.0,
        step=0.001,
        format="%.4f",
        key="pid_kd"
    )

st.caption(
    "PID calculations are executed inside OpenPLC. "
    "Dashboard sends the settings through Modbus TCP."
)

st.divider()


# =================================
# Motor Load Control
# =================================

st.subheader("⚙️ Motor Load Control")

load_torque = st.slider(
    "Load Torque (Nm)",
    min_value=0.0,
    max_value=0.30,
    step=0.005,
    format="%.3f Nm",
    key="load_torque"
)

write_load_file(load_torque)
saved_load = read_load_file()

load_col1, load_col2 = st.columns(2)
load_col1.metric("Dashboard Load", f"{load_torque:.3f} Nm")
load_col2.metric("Python Input File", f"{saved_load:.3f} Nm")

st.divider()


# =================================
# Live Measurements Layout
# =================================

st.subheader("📊 Live Motor Measurements")

status_box = st.empty()
fault_box = st.empty()

c1, c2, c3 = st.columns(3)
voltage_box = c1.empty()
current_box = c2.empty()
speed_box = c3.empty()

st.divider()

st.subheader("🔄 PID Controller Output")
p1, p2 = st.columns(2)
pid_output_box = p1.empty()
error_box = p2.empty()

st.divider()

st.subheader("📈 Live Trends")
chart_box = st.empty()

st.divider()

st.subheader("🛡️ Fault Control")


# =================================
# OpenPLC Connection
# =================================

client = ModbusTcpClient(
    PLC_IP,
    port=PLC_PORT,
    timeout=3
)

try:
    if not client.connect():
        st.error("Cannot connect to OpenPLC Runtime")
        st.stop()

    # Send PID settings to PLC (same existing register mapping).
    pid_settings = (
        float_to_registers(speed_setpoint)
        + float_to_registers(kp)
        + float_to_registers(ki)
        + float_to_registers(kd)
    )

    settings_result = client.write_registers(
        address=PID_SETTINGS_REGISTER,
        values=pid_settings
    )

    if settings_result.isError():
        st.error("Failed to send PID settings to OpenPLC")
        st.stop()

    # Reset Overcurrent Fault
    if st.button("🔄 Reset Overcurrent Fault", type="primary"):
        reset_result = client.write_coil(
            address=RESET_COIL,
            value=True
        )

        if reset_result.isError():
            st.error("Reset command failed")
        else:
            time.sleep(0.2)
            off_result = client.write_coil(
                address=RESET_COIL,
                value=False
            )

            if off_result.isError():
                st.error("Could not release reset command")
            else:
                st.success("Reset pulse sent successfully")

    # Read Motor and Fault Status
    coil_result = client.read_coils(
        address=0,
        count=4
    )

    if coil_result.isError():
        st.error("Cannot read motor status")
        st.stop()

    motor_on = bool(coil_result.bits[MOTOR_COIL])
    overcurrent_fault = bool(coil_result.bits[FAULT_COIL])

    # Read Motor Measurements
    register_result = client.read_holding_registers(
        address=RPM_REGISTER,
        count=6
    )

    if register_result.isError():
        st.error("Cannot read motor measurements")
        st.stop()

    registers = register_result.registers
    rpm = registers_to_float(registers[0:2])
    current = registers_to_float(registers[2:4])
    voltage = registers_to_float(registers[4:6])

    # Read PID Output
    pid_result = client.read_holding_registers(
        address=PID_OUTPUT_REGISTER,
        count=2
    )

    if pid_result.isError():
        st.error("Cannot read PID output")
        st.stop()

    pid_output = registers_to_float(pid_result.registers)

    # Validate measurements
    values = [rpm, current, voltage, pid_output]
    if not all(math.isfinite(value) for value in values):
        st.error("Invalid measurement received from PLC")
        st.stop()

    # Record live history
    elapsed = time.time() - st.session_state.start_time
    st.session_state.times.append(round(elapsed, 2))
    st.session_state.speeds.append(round(rpm, 2))
    st.session_state.currents.append(round(current, 2))

    # Motor Status
    if overcurrent_fault:
        status_box.error("🔴 MOTOR STOPPED")
        fault_box.error("⚠️ OVERCURRENT FAULT DETECTED")
    elif motor_on:
        status_box.success("🟢 MOTOR RUNNING")
        fault_box.success("✅ NO ACTIVE FAULT")
    else:
        status_box.warning("🟡 MOTOR STOPPED")
        fault_box.success("✅ NO ACTIVE FAULT")

    # Live Measurements
    voltage_box.metric("Motor Voltage", f"{voltage:.2f} V")
    current_box.metric("Motor Current", f"{current:.2f} A")
    speed_box.metric(
        "Actual Speed",
        f"{rpm:.2f} RPM",
        delta=f"{rpm - speed_setpoint:.2f} RPM"
    )

    # PID Output Monitoring
    pid_output_box.metric("PID Output Voltage", f"{pid_output:.2f} V")
    error_box.metric("Speed Error", f"{speed_setpoint - rpm:.2f} RPM")

    # Live Chart
    chart_box.line_chart({
        "Speed (RPM)": list(st.session_state.speeds),
        "Current (A)": list(st.session_state.currents)
    })

finally:
    client.close()


# =================================
# Historical PID Analysis
# =================================

st.divider()
render_log_analysis()


# =================================
# Dashboard Refresh
# =================================

time.sleep(UPDATE_INTERVAL)
st.rerun()
