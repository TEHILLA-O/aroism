"""PDF experiment reports.

Charts are drawn from recorded telemetry. The narrative distinguishes
simulated measurements, acceptance thresholds, and unverified assumptions.
"""

from __future__ import annotations

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from fpdf import FPDF


def _plot(telemetry: dict[str, list[float]], path: Path) -> None:
    if "time" not in telemetry or not telemetry["time"]:
        return
    time = np.asarray(telemetry["time"])
    figure, axes = plt.subplots(2, 2, figsize=(10, 6), constrained_layout=True)
    figure.patch.set_facecolor("#10141c")
    for axis in axes.ravel():
        axis.set_facecolor("#171c26")
        axis.tick_params(colors="#d5d2cc")
        axis.grid(color="#2c3342", linewidth=0.4)
        for spine in axis.spines.values():
            spine.set_color("#2c3342")
    axes[0, 0].plot(telemetry["x"], telemetry["y"], color="#3ddcff", linewidth=1.2)
    axes[0, 0].set_title("Horizontal trajectory", color="#eceae6")
    axes[0, 0].set_xlabel("East (m)", color="#d5d2cc")
    axes[0, 0].set_ylabel("North (m)", color="#d5d2cc")
    axes[0, 1].plot(time, telemetry["z"], color="#3ddc97", linewidth=1.2)
    axes[0, 1].set_title("Altitude", color="#eceae6")
    axes[0, 1].set_ylabel("Up (m)", color="#d5d2cc")
    if "power_w" in telemetry:
        axes[1, 0].plot(time, telemetry["power_w"], color="#f0b429", linewidth=1.0)
    axes[1, 0].set_title("Estimated electrical power", color="#eceae6")
    axes[1, 0].set_ylabel("W", color="#d5d2cc")
    if "ex" in telemetry:
        error = np.sqrt(np.square(telemetry["ex"]) + np.square(telemetry["ey"]) + np.square(telemetry["ez"]))
        axes[1, 1].plot(time, error, color="#ff8b7b", linewidth=1.0)
    axes[1, 1].set_title("Position error", color="#eceae6")
    axes[1, 1].set_ylabel("m", color="#d5d2cc")
    figure.savefig(path, dpi=120)
    plt.close(figure)


def write_report(result: dict, telemetry: dict[str, list[float]], destination: str | Path) -> Path:
    destination = Path(destination)
    destination.parent.mkdir(parents=True, exist_ok=True)
    chart = destination.with_suffix(".png")
    _plot(telemetry, chart)
    metrics = result.get("metrics", {})
    meta = result.get("metadata", {})
    pdf = FPDF()
    pdf.set_auto_page_break(auto=True, margin=14)
    pdf.add_page()
    pdf.set_font("Helvetica", "B", 16)
    pdf.multi_cell(0, 10, "AeroSim experiment report", new_x="LMARGIN", new_y="NEXT")
    pdf.set_font("Helvetica", size=10)
    lines = [
        f"Scenario: {meta.get('scenario_id', 'unknown')}",
        f"Simulator {meta.get('simulator_version')}  controller {meta.get('controller_version')}",
        f"Seed {meta.get('seed')}  fingerprint {meta.get('config_fingerprint')}",
        f"Physics timestep {meta.get('physics_timestep')} s  duration {metrics.get('duration_s')} s",
        f"World: {meta.get('world')}",
        "",
        "These numbers are simulated. They are not flight-test measurements and they",
        "do not certify a real aircraft.",
        "",
        f"Mission state: {metrics.get('mission_state')} ({metrics.get('mission_reason')})",
        f"Position RMSE: {metrics.get('position_rmse_m')} m",
        f"Max position error: {metrics.get('max_position_error_m')} m",
        f"Max tilt: {metrics.get('max_tilt_rad')} rad",
        f"Settling time: {metrics.get('settling_time_s')} s",
        f"Estimated energy: {metrics.get('energy_j')} J",
        f"Collisions: {metrics.get('collision_count')}",
        f"Controller saturation events: {metrics.get('saturation_events')}",
        "",
        "Thresholds used by the automated hover check, when that scenario is run:",
        "position RMSE < 0.20 m, max error < 0.45 m, max tilt < 0.35 rad.",
        "",
        "Model limitations: no CFD, no rotor downwash, no ground effect,",
        "GNSS is a local-frame noise model, and battery power is proportional to rotor speed cubed.",
    ]
    for line in lines:
        pdf.multi_cell(0, 5, line, new_x="LMARGIN", new_y="NEXT")
    if chart.exists():
        pdf.add_page()
        pdf.set_font("Helvetica", "B", 12)
        pdf.multi_cell(0, 8, "Recorded telemetry", new_x="LMARGIN", new_y="NEXT")
        pdf.image(str(chart), w=180)
    pdf.output(str(destination))
    return destination
