
import numpy as np
import csv
import io
from dash import Dash, dcc, html, Input, Output, State, ctx
import plotly.graph_objects as go
from plotly.subplots import make_subplots

# =========================================================
# 1. APPLICATION SETTINGS
# =========================================================

app = Dash(__name__)
app.title = "DC Motor PID Dashboard"

SIM_DT = 0.05          # Simulation step in seconds
MAX_POINTS = 400      # Maximum displayed samples

DEFAULTS = {
    "R": 2.0,
    "L": 0.5,
    "Ke": 0.1,
    "Kt": 0.1,
    "J": 0.02,
    "b": 0.2,
    "T_load": 0.05,
    "setpoint": 2.0,
    "Kp": 2.0,
    "Ki": 5.0,
    "Kd": 0.3,
    "V_min": 0.0,
    "V_max": 12.0,
}


# =========================================================
# 2. INITIAL SIMULATION STATE
# =========================================================

def new_simulation():
    return {
        "x": [0.0, 0.0, 0.0],
        "t": [0.0],
        "current": [0.0],
        "speed": [0.0],
        "voltage": [0.0],
        "P": [0.0],
        "I": [0.0],
        "D": [0.0],
        "running": False,
    }


# =========================================================
# 3. MOTOR AND PID MODEL
# =========================================================

def calculate_outputs(x, p):
    current, speed, integral_error = x

    error = p["setpoint"] - speed

    d_speed_dt = (
        p["Kt"] * current
        - p["b"] * speed
        - p["T_load"]
    ) / p["J"]

    P = p["Kp"] * error
    I = p["Ki"] * integral_error
    D = -p["Kd"] * d_speed_dt

    voltage_raw = P + I + D

    voltage = np.clip(
        voltage_raw,
        p["V_min"],
        p["V_max"]
    )

    return {
        "error": error,
        "acceleration": d_speed_dt,
        "P": P,
        "I": I,
        "D": D,
        "voltage_raw": voltage_raw,
        "voltage": voltage,
    }


def motor_derivatives(x, p):
    current, speed, integral_error = x

    out = calculate_outputs(x, p)

    voltage = out["voltage"]
    error = out["error"]

    di_dt = (
        voltage
        - p["R"] * current
        - p["Ke"] * speed
    ) / p["L"]

    d_speed_dt = out["acceleration"]

    # Conditional integration anti-windup
    if (
        (out["voltage_raw"] > p["V_max"] and error > 0)
        or
        (out["voltage_raw"] < p["V_min"] and error < 0)
    ):
        d_integral_dt = 0.0
    else:
        d_integral_dt = error

    return np.array([
        di_dt,
        d_speed_dt,
        d_integral_dt
    ])


# =========================================================
# 4. RUNGE-KUTTA 4 INTEGRATION
# =========================================================

def rk4_step(x, p, dt):
    x = np.array(x, dtype=float)

    max_rate = max(
        p["R"] / p["L"],
        p["b"] / p["J"],
        p["Kt"] / p["J"],
        p["Ke"] / p["L"],
        1.0
    )

    substeps = max(
        1,
        int(np.ceil(dt * max_rate))
    )

    h = dt / substeps

    for _ in range(substeps):

        k1 = motor_derivatives(x, p)
        k2 = motor_derivatives(x + 0.5 * h * k1, p)
        k3 = motor_derivatives(x + 0.5 * h * k2, p)
        k4 = motor_derivatives(x + h * k3, p)

        x = x + (h / 6.0) * (
            k1 + 2*k2 + 2*k3 + k4
        )

    return x.tolist()


# =========================================================
# 5. TRANSFER FUNCTION AND POLES
# =========================================================

def motor_model_info(p):
    num = [p["Kt"]]

    den = [
        p["L"] * p["J"],
        p["L"] * p["b"] + p["R"] * p["J"],
        p["R"] * p["b"] + p["Kt"] * p["Ke"]
    ]

    poles = np.roots(den)

    return num, den, poles


# =========================================================
# 6. SLIDER COMPONENT
# =========================================================

def make_slider(label, component_id, minimum, maximum,
                step, value, digits=2):

    return html.Div(
        [
            html.Label(
                f"{label}:",
                style={"fontWeight": "bold"}
            ),

            dcc.Slider(
                id=component_id,
                min=minimum,
                max=maximum,
                step=step,
                value=value,
                marks=None,
                tooltip={
                    "placement": "bottom",
                    "always_visible": True
                }
            )
        ],
        style={
            "padding": "8px 12px",
            "marginBottom": "8px"
        }
    )


# =========================================================
# 7. DASHBOARD LAYOUT
# =========================================================

def section_title(text):
    return html.H3(
        text,
        style={
            "borderBottom": "2px solid #dddddd",
            "paddingBottom": "8px",
            "marginTop": "15px"
        }
    )


app.layout = html.Div(
    [

        html.H1(
            "DC Motor - Interactive PID Control",
            style={"textAlign": "center"}
        ),
        html.Button(
            "Download Current Run CSV",
            id="download-button",
            n_clicks=0
        ),

        html.P(
            "Live simulation, parameter tuning and performance analysis",
            style={
                "textAlign": "center",
                "color": "#666666"
            }
        ),

        dcc.Store(
            id="sim-store",
            data=new_simulation()
        ),
        dcc.Download(id="download-data"),

        dcc.Store(
            id="compare-store",
            data=[]
        ),

        dcc.Interval(
            id="timer",
            interval=200,
            n_intervals=0,
            disabled=False
        ),

        # ---------------------------------------------
        # CONTROL BUTTONS
        # ---------------------------------------------

        html.Div(
            [
                html.Button(
                    "Start",
                    id="start-button",
                    n_clicks=0
                ),

                html.Button(
                    "Pause",
                    id="pause-button",
                    n_clicks=0
                ),

                html.Button(
                    "Reset",
                    id="reset-button",
                    n_clicks=0
                ),

                html.Button(
                    "Save Current Run",
                    id="save-button",
                    n_clicks=0
                ),

                html.Button(
                    "Clear Comparisons",
                    id="clear-button",
                    n_clicks=0
                )
            ],
            style={
                "display": "flex",
                "gap": "10px",
                "justifyContent": "center",
                "flexWrap": "wrap",
                "margin": "20px"
            }
        ),

        html.H4(
            id="status",
            children="Simulation stopped",
            style={"textAlign": "center"}
        ),

        # ---------------------------------------------
        # PARAMETER CONTROLS
        # ---------------------------------------------

        html.Div(
            [

                html.Div(
                    [
                        section_title("Motor Parameters"),

                        make_slider(
                            "Resistance R (Ohm)",
                            "R",
                            0.1, 10, 0.1, 2.0
                        ),

                        make_slider(
                            "Inductance L (H)",
                            "L",
                            0.01, 2, 0.01, 0.5
                        ),

                        make_slider(
                            "Back EMF Ke",
                            "Ke",
                            0.01, 1, 0.01, 0.1
                        ),

                        make_slider(
                            "Torque Constant Kt",
                            "Kt",
                            0.01, 1, 0.01, 0.1
                        ),

                        make_slider(
                            "Inertia J",
                            "J",
                            0.001, 0.2, 0.001, 0.02
                        ),

                        make_slider(
                            "Friction b",
                            "b",
                            0.001, 2, 0.001, 0.2
                        ),

                        make_slider(
                            "Load Torque (N.m)",
                            "T_load",
                            0, 1, 0.01, 0.05
                        )
                    ],
                    style={
                        "flex": "1",
                        "minWidth": "300px"
                    }
                ),

                html.Div(
                    [
                        section_title("PID Controller"),

                        make_slider(
                            "Setpoint (rad/s)",
                            "setpoint",
                            0, 20, 0.1, 2.0
                        ),

                        make_slider(
                            "Kp",
                            "Kp",
                            0, 20, 0.1, 2.0
                        ),

                        make_slider(
                            "Ki",
                            "Ki",
                            0, 30, 0.1, 5.0
                        ),

                        make_slider(
                            "Kd",
                            "Kd",
                            0, 5, 0.01, 0.3
                        ),

                        section_title("Voltage Limits"),

                        make_slider(
                            "Minimum Voltage",
                            "V_min",
                            0, 5, 0.1, 0.0
                        ),

                        make_slider(
                            "Maximum Voltage",
                            "V_max",
                            1, 24, 0.5, 12.0
                        )
                    ],
                    style={
                        "flex": "1",
                        "minWidth": "300px"
                    }
                )
            ],
            style={
                "display": "flex",
                "flexWrap": "wrap",
                "gap": "25px",
                "padding": "15px"
            }
        ),

        # ---------------------------------------------
        # LIVE GRAPHS
        # ---------------------------------------------

        section_title("Live Simulation"),

        dcc.Graph(id="speed-graph"),

        dcc.Graph(id="current-graph"),

        dcc.Graph(id="voltage-graph"),

        dcc.Graph(id="pid-graph"),

        dcc.Graph(id="error-graph"),

        # ---------------------------------------------
        # PERFORMANCE METRICS
        # ---------------------------------------------

        section_title("Performance Metrics"),

        html.Div(
            id="metrics",
            style={
                "display": "grid",
                "gridTemplateColumns":
                    "repeat(auto-fit, minmax(180px, 1fr))",
                "gap": "12px"
            }
        ),

        # ---------------------------------------------
        # MATHEMATICAL MODEL
        # ---------------------------------------------

        section_title("Motor Transfer Function"),

        html.Pre(
            id="transfer-function",
            style={
                "backgroundColor": "#eeeeee",
                "padding": "15px",
                "whiteSpace": "pre-wrap"
            }
        ),

        # ---------------------------------------------
        # COMPARISON
        # ---------------------------------------------

        section_title("Experiment Comparison"),

        html.P(
            "Save a run to compare its speed response with later experiments."
        ),

        dcc.Graph(id="comparison-graph"),

    ],
    style={
        "maxWidth": "1500px",
        "margin": "auto",
        "padding": "20px",
        "fontFamily": "Arial"
    }
)


# =========================================================
# 8. FIGURE HELPERS
# =========================================================

def make_line_figure(time, series, title, y_title):
    fig = go.Figure()

    for values, name in series:
        fig.add_trace(
            go.Scatter(
                x=time,
                y=values,
                mode="lines+markers",
                name=name,
                marker=dict(size=4)
            )
        )

    fig.update_layout(
        title=title,
        xaxis_title="Time (seconds)",
        yaxis_title=y_title,
        template="plotly_white",
        margin=dict(l=50, r=20, t=50, b=45),
        uirevision=title
    )

    return fig


def metric_card(label, value):
    return html.Div(
        [
            html.Div(
                label,
                style={
                    "fontSize": "14px",
                    "color": "#666666"
                }
            ),

            html.H3(
                value,
                style={"margin": "8px 0"}
            )
        ],
        style={
            "padding": "15px",
            "border": "1px solid #dddddd",
            "borderRadius": "8px",
            "backgroundColor": "#fafafa"
        }
    )


# =========================================================
# 9. MAIN DASHBOARD CALLBACK
# =========================================================

@app.callback(

    Output("sim-store", "data"),
    Output("compare-store", "data"),
    
    Output("speed-graph", "figure"),
    Output("current-graph", "figure"),
    Output("voltage-graph", "figure"),
    Output("pid-graph", "figure"),
    Output("error-graph", "figure"),

    Output("metrics", "children"),
    Output("transfer-function", "children"),
    Output("comparison-graph", "figure"),
    Output("status", "children"),

    Input("timer", "n_intervals"),

    Input("start-button", "n_clicks"),
    Input("pause-button", "n_clicks"),
    Input("reset-button", "n_clicks"),
    Input("save-button", "n_clicks"),
    Input("clear-button", "n_clicks"),

    Input("R", "value"),
    Input("L", "value"),
    Input("Ke", "value"),
    Input("Kt", "value"),
    Input("J", "value"),
    Input("b", "value"),
    Input("T_load", "value"),

    Input("setpoint", "value"),
    Input("Kp", "value"),
    Input("Ki", "value"),
    Input("Kd", "value"),

    Input("V_min", "value"),
    Input("V_max", "value"),

    State("sim-store", "data"),
    State("compare-store", "data"),

)


def update_dashboard(

    n_intervals,

    start_clicks,
    pause_clicks,
    reset_clicks,
    save_clicks,
    clear_clicks,

    R, L, Ke, Kt, J, b, T_load,

    setpoint, Kp, Ki, Kd,

    V_min, V_max,

    sim,
    comparisons

):
    

    # Current parameter values
    p = {
        "R": R,
        "L": L,
        "Ke": Ke,
        "Kt": Kt,
        "J": J,
        "b": b,
        "T_load": T_load,
        "setpoint": setpoint,
        "Kp": Kp,
        "Ki": Ki,
        "Kd": Kd,
        "V_min": V_min,
        "V_max": max(V_min, V_max)
    }

    triggered = ctx.triggered_id

    # ---------------------------------------------
    # BUTTON ACTIONS
    # ---------------------------------------------

    if triggered == "start-button":
        sim["running"] = True

    elif triggered == "pause-button":
        sim["running"] = False

    elif triggered == "reset-button":
        sim = new_simulation()

    elif triggered == "clear-button":
        comparisons = []

    elif triggered == "save-button":

        if len(sim["t"]) > 1:

            label = (
                f"Kp={Kp}, Ki={Ki}, Kd={Kd}, "
                f"Load={T_load}"
            )

            comparisons.append({
                "label": label,
                "time": sim["t"].copy(),
                "speed": sim["speed"].copy()
            })

    # ---------------------------------------------
    # LIVE SIMULATION STEP
    # ---------------------------------------------

    if triggered == "timer" and sim["running"]:

        new_x = rk4_step(
            sim["x"],
            p,
            SIM_DT
        )

        sim["x"] = new_x

        new_time = sim["t"][-1] + SIM_DT

        sim["t"].append(new_time)

        sim["current"].append(new_x[0])
        sim["speed"].append(new_x[1])

        outputs = calculate_outputs(new_x, p)

        sim["voltage"].append(outputs["voltage"])
        sim["P"].append(outputs["P"])
        sim["I"].append(outputs["I"])
        sim["D"].append(outputs["D"])

        # Keep the graph history limited
        for key in [
            "t", "current", "speed",
            "voltage", "P", "I", "D"
        ]:
            sim[key] = sim[key][-MAX_POINTS:]

    # ---------------------------------------------
    # REFRESH CURRENT CONTROLLER OUTPUT
    # ---------------------------------------------

    outputs = calculate_outputs(sim["x"], p)

    sim["voltage"][-1] = outputs["voltage"]
    sim["P"][-1] = outputs["P"]
    sim["I"][-1] = outputs["I"]
    sim["D"][-1] = outputs["D"]

    time = sim["t"]
    current = sim["current"]
    speed = sim["speed"]
    voltage = sim["voltage"]

    error_values = [
        setpoint - value for value in speed
    ]

    # ---------------------------------------------
    # SPEED GRAPH
    # ---------------------------------------------

    speed_fig = make_line_figure(
        time,
        [
            (speed, "Actual Speed"),
            (
                [setpoint] * len(time),
                "Setpoint"
            )
        ],
        "Motor Speed Response",
        "Angular Speed (rad/s)"
    )

    # ---------------------------------------------
    # CURRENT GRAPH
    # ---------------------------------------------

    current_fig = make_line_figure(
        time,
        [
            (current, "Motor Current")
        ],
        "Motor Current",
        "Current (A)"
    )

    # ---------------------------------------------
    # VOLTAGE GRAPH
    # ---------------------------------------------

    voltage_fig = make_line_figure(
        time,
        [
            (voltage, "Control Voltage"),
            (
                [p["V_max"]] * len(time),
                "Maximum Voltage"
            ),
            (
                [p["V_min"]] * len(time),
                "Minimum Voltage"
            )
        ],
        "PID Controller Output",
        "Voltage (V)"
    )

    # ---------------------------------------------
    # PID COMPONENTS GRAPH
    # ---------------------------------------------

    pid_fig = make_line_figure(
        time,
        [
            (sim["P"], "P Contribution"),
            (sim["I"], "I Contribution"),
            (sim["D"], "D Contribution")
        ],
        "PID Controller Components",
        "Voltage Contribution (V)"
    )

    # ---------------------------------------------
    # ERROR GRAPH
    # ---------------------------------------------

    error_fig = make_line_figure(
        time,
        [
            (error_values, "Speed Error")
        ],
        "Tracking Error",
        "Error (rad/s)"
    )

    # ---------------------------------------------
    # PERFORMANCE METRICS
    # ---------------------------------------------

    final_speed = speed[-1]
    final_current = current[-1]
    final_voltage = voltage[-1]

    final_error = setpoint - final_speed

    peak_speed = max(speed)

    if abs(setpoint) > 1e-12:
        overshoot = max(
            0.0,
            (peak_speed - setpoint) / abs(setpoint) * 100
        )
    else:
        overshoot = 0.0

    # Rise time: 10% to 90% of setpoint
    if setpoint > 0:

        indices_10 = [
            i for i, value in enumerate(speed)
            if value >= 0.1 * setpoint
        ]

        indices_90 = [
            i for i, value in enumerate(speed)
            if value >= 0.9 * setpoint
        ]

        if indices_10 and indices_90:

            rise_time = (
                time[indices_90[0]]
                - time[indices_10[0]]
            )

            rise_text = f"{rise_time:.3f} s"

        else:
            rise_text = "Not reached"

    else:
        rise_text = "N/A"

    # Settling time: remain within +/- 2% of setpoint
    if abs(setpoint) > 1e-12:

        lower = setpoint - 0.02 * abs(setpoint)
        upper = setpoint + 0.02 * abs(setpoint)

        outside = [
            i for i, value in enumerate(speed)
            if value < lower or value > upper
        ]

        if not outside:
            settling_text = "0.000 s"

        elif outside[-1] == len(speed) - 1:
            settling_text = "Not settled"

        else:
            settling_text = (
                f"{time[outside[-1] + 1]:.3f} s"
            )

    else:
        settling_text = "N/A"

    metrics = [

        metric_card(
            "Final Speed",
            f"{final_speed:.4f} rad/s"
        ),

        metric_card(
            "Desired Speed",
            f"{setpoint:.4f} rad/s"
        ),

        metric_card(
            "Final Error",
            f"{final_error:.5f} rad/s"
        ),

        metric_card(
            "Final Current",
            f"{final_current:.4f} A"
        ),

        metric_card(
            "Final Voltage",
            f"{final_voltage:.4f} V"
        ),

        metric_card(
            "Peak Speed",
            f"{peak_speed:.4f} rad/s"
        ),

        metric_card(
            "Overshoot",
            f"{overshoot:.3f} %"
        ),

        metric_card(
            "Rise Time",
            rise_text
        ),

        metric_card(
            "Settling Time",
            settling_text
        ),

        metric_card(
            "Simulation Time",
            f"{time[-1]:.2f} s"
        )
    ]

    # ---------------------------------------------
    # TRANSFER FUNCTION AND POLES
    # ---------------------------------------------

    num, den, poles = motor_model_info(p)

    transfer_text = (
        f"Numerator: {num}\n"
        f"Denominator: {den}\n\n"
        f"Transfer Function:\n"
        f"G(s) = {num[0]} / "
        f"({den[0]}s^2 + {den[1]}s + {den[2]})\n\n"
        f"Motor Poles:\n{poles}"
    )

    # ---------------------------------------------
    # COMPARISON GRAPH
    # ---------------------------------------------

    comparison_fig = go.Figure()

    for run in comparisons:

        comparison_fig.add_trace(
            go.Scatter(
                x=run["time"],
                y=run["speed"],
                mode="lines",
                name=run["label"]
            )
        )

    comparison_fig.add_trace(
        go.Scatter(
            x=time,
            y=speed,
            mode="lines",
            name="Current Run",
            line=dict(width=3, dash="dash")
        )
    )

    comparison_fig.add_hline(
        y=setpoint,
        line_dash="dot",
        annotation_text="Setpoint"
    )

    comparison_fig.update_layout(
        title="Speed Response Comparison",
        xaxis_title="Time (seconds)",
        yaxis_title="Angular Speed (rad/s)",
        template="plotly_white",
        uirevision="comparison"
    )

    # ---------------------------------------------
    # STATUS
    # ---------------------------------------------

    status = (
        "Simulation RUNNING"
        if sim["running"]
        else "Simulation PAUSED"
    )

    return (
    sim,
    comparisons,
    speed_fig,
    current_fig,
    voltage_fig,
    pid_fig,
    error_fig,
    metrics,
    transfer_text,
    comparison_fig,
    status
)


# =========================================================
# 10. RUN APPLICATION
# =========================================================
@app.callback(
    Output("download-data", "data"),
    Input("download-button", "n_clicks"),
    State("sim-store", "data"),
    prevent_initial_call=True
)
def download_results(n_clicks, sim):

    if not sim or len(sim["t"]) == 0:
        return None

    output = io.StringIO()
    writer = csv.writer(output)

    writer.writerow([
        "Time (s)",
        "Current (A)",
        "Speed (rad/s)",
        "Voltage (V)",
        "P Contribution (V)",
        "I Contribution (V)",
        "D Contribution (V)"
    ])

    for i in range(len(sim["t"])):
        writer.writerow([
            sim["t"][i],
            sim["current"][i],
            sim["speed"][i],
            sim["voltage"][i],
            sim["P"][i],
            sim["I"][i],
            sim["D"][i]
        ])

    return dcc.send_string(
        output.getvalue(),
        "DC_Motor_Experiment.csv"
    )
if __name__ == "__main__":

    app.run(
        debug=True,
        host="127.0.0.1",
        port=8050
    )
