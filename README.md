# DC Motor Control Lab

A PLC-based DC motor control and simulation project integrating **OpenPLC, Python, Modbus TCP, and Streamlit**.

The project demonstrates industrial automation concepts, including motor start/stop control, PID-based speed regulation, overload protection, real-time monitoring, and load simulation.

## 1. Project Overview

DC Motor Control Lab is a virtual motor control environment designed to demonstrate how a PLC can control and monitor a DC motor through an industrial communication protocol.

The system combines:

- **OpenPLC:** Executes the PLC control logic.
- **Python:** Simulates the DC motor's electrical and mechanical behavior.
- **Modbus TCP:** Exchanges data between the PLC and the Python application.
- **Streamlit:** Provides a real-time monitoring and control dashboard.

The system allows the operator to start and stop the motor, adjust the speed setpoint, tune PID parameters, change the mechanical load, and monitor motor performance.

## 2. System Architecture

The project consists of three main components:

### PLC Control — OpenPLC

The PLC program handles:

- Motor start/stop logic.
- Motor run-state control.
- Overcurrent fault detection.
- Fault reset logic.
- Emergency stop and overload interlocks.
- PID-based motor speed control.

The PID controller is implemented as a Structured Text Function Block and integrated into the PLC program.

### Motor Simulation — Python

The Python application simulates the DC motor using its electrical and mechanical equations.

The model considers:

- Armature voltage.
- Armature current.
- Motor resistance and inductance.
- Back electromotive force.
- Motor torque.
- Rotor inertia and friction.
- External mechanical load.

The simulation exchanges motor commands and measurements with OpenPLC through Modbus TCP.

### Monitoring Dashboard — Streamlit

The dashboard provides an operator interface for:

- Motor start/stop monitoring.
- Actual motor speed.
- Motor current.
- Applied voltage.
- PID output.
- Speed setpoint adjustment.
- PID parameter adjustment (Kp, Ki, Kd).
- Mechanical load adjustment.
- Real-time performance visualization.

## 3. PID Speed Control

The PLC implements a closed-loop PID controller.

The controller compares the desired speed (Setpoint) with the actual motor speed (Process Value).

The resulting control output determines the motor's applied voltage.

The PID output is limited to the motor supply range:

- Minimum output: 0 V
- Maximum output: 12 V

The controller includes integral anti-windup logic and derivative action based on the measured process value.

## 4. Protection and Interlocks

The PLC includes protection and interlocking logic designed to prevent unintended motor operation.

Implemented functions include:

- Overcurrent protection.
- Stop command handling.
- Emergency stop interlock.
- Overload interlock.
- Manual fault reset.
- Prevention of automatic restart after a protection event.

The protection logic operates independently of the PID control function.

**Note:** This is a simulation and educational project. Its software interlocks are not a substitute for certified safety hardware or safety-rated control systems in real industrial installations.

## 5. Modbus TCP Communication

The PLC and Python simulation communicate using Modbus TCP.

Default connection settings:

| Parameter | Value |
|---|---|
| Protocol | Modbus TCP |
| PLC IP | 192.168.208.1 |
| Port | 502 |

### Coil Mapping

| Address | Signal |
|---|---|
| Coil 0 | Motor_Run |
| Coil 2 | Overcurrent_Fault |
| Coil 3 | Fault_Reset_Cmd |

### Holding Register Mapping

Each REAL value is transferred as a 32-bit floating-point number using two consecutive 16-bit registers.

| Registers | Signal |
|---|---|
| HR 0–1 | Motor Speed (RPM) |
| HR 2–3 | Motor Current (A) |
| HR 4–5 | Motor Voltage (V) |
| HR 6–7 | Overcurrent Limit |
| HR 8–9 | PID Output (V) |
| HR 10–11 | Speed Setpoint (RPM) |
| HR 12–13 | PID Kp |
| HR 14–15 | PID Ki |
| HR 16–17 | PID Kd |

Floating-point register encoding uses Big Endian format.

## 6. Project Structure

```text
dc_motor/
│
├── Archive/
│   ├── Tests/
│   │   ├── modbus_read_test.py
│   │   ├── modbus_register_test.py
│   │   └── modbus_test.py
│   │
│   ├── motor_dashboard.py
│   ├── motor_model.py
│   └── routh_hurwitz.py
│
├── Virtual_Motor_Control_Lab.xml
├── dashboard.py
├── dc_motor_sim.py
├── dc_motor_load.json
├── dc_motor_log.csv
├── README.md
└── .gitignore
```

The `Archive` directory contains previous experiments, test scripts, and alternative implementations.

Runtime data files such as `dc_motor_load.json` and `dc_motor_log.csv` are generated or updated during operation and are excluded from Git tracking.

## 7. Requirements

- Ubuntu or Ubuntu under WSL.
- Python 3.
- OpenPLC Runtime.
- OpenPLC Editor.
- A working Modbus TCP connection between OpenPLC and Python.
- Python dependencies used by the dashboard and simulation.

## 8. Installation and Setup

Clone the repository:

```bash
git clone https://github.com/Johara821/DC-Motor-Control-Lab-.git
cd DC-Motor-Control-Lab-
```

Create and activate a Python virtual environment:

```bash
python3 -m venv .venv
source .venv/bin/activate
```

Install the required Python packages:

```bash
pip install pymodbus streamlit pandas
```

Note: Install any additional dependencies required by the Python scripts if they are not already available in your environment.

## 9. Running the Project

### Step 1 — Start OpenPLC

Start OpenPLC Runtime and load the PLC program:

`Virtual_Motor_Control_Lab.xml`

Verify that the runtime is active and Modbus TCP communication is available.

### Step 2 — Start the Motor Simulation

Open a terminal:

```bash
cd ~/robotics_projects/dc_motor
source .venv/bin/activate
python dc_motor_sim.py
```

The Python application connects to the PLC, reads motor control signals and PID output, simulates motor behavior, and sends measurements back to the PLC.

### Step 3 — Start the Dashboard

Open a second terminal:

```bash
cd ~/robotics_projects/dc_motor
source .venv/bin/activate
streamlit run dashboard.py
```

Open the local URL displayed by Streamlit in your browser.

## 10. Typical Operating Sequence

1. Start OpenPLC Runtime.
2. Run the Python motor simulation.
3. Launch the Streamlit dashboard.
4. Set the desired motor speed.
5. Adjust PID parameters if required.
6. Start the motor.
7. Monitor actual speed, current, voltage, and PID output.
8. Change the mechanical load and observe the controller response.
9. Stop the motor or test the protection functions.

## 11. Main Technologies

- Siemens PLC engineering background and IEC 61131-3 programming concepts.
- OpenPLC.
- Ladder Diagram (LD).
- Structured Text (ST).
- PID control.
- Python.
- Modbus TCP.
- Streamlit.
- Real-time simulation and monitoring.

## 12. Project Purpose

This project is an educational and practical demonstration of PLC-based motor control and industrial automation.

It brings together PLC programming, closed-loop control, industrial communication, software-based simulation, and operator monitoring in one integrated environment.

The project can also serve as a foundation for further development involving timers, counters, reusable Function Blocks, sequence control, and advanced automation applications.
