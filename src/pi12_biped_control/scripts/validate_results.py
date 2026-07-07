#!/usr/bin/env python3
"""Validate one simulator run and generate plots plus a JSON report."""
import argparse
import csv
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np


def read_csv(path):
    if not path.is_file():
        raise ValueError(f"missing file: {path}")
    with path.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    if not rows:
        raise ValueError(f"no data rows: {path}")
    try:
        return {key: np.asarray([float(row[key]) for row in rows]) for key in rows[0]}
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError(f"invalid numeric CSV data in {path}: {error}") from error


def write_failure(root, message):
    summary = {"result": "ERROR", "error": message, "checks": {}, "metrics": {}}
    root.mkdir(parents=True, exist_ok=True)
    (root / "validation_summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(json.dumps(summary, indent=2))
    return 2


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", required=True)
    parser.add_argument("--urdf", required=True)
    parser.add_argument("--mu", type=float, default=.65)
    parser.add_argument("--mpc-budget-ms", type=float, default=10.)
    parser.add_argument("--wbc-budget-ms", type=float, default=4.)
    parser.add_argument("--min-samples", type=int, default=10)
    args = parser.parse_args()
    root = Path(args.input)
    try:
        diagnostics = read_csv(root / "diagnostics.csv")
        torques = read_csv(root / "wbc_torques.csv")
        joints = read_csv(root / "joint_states.csv")
        if min(len(diagnostics["time"]), len(torques["time"]), len(joints["time"])) < args.min_samples:
            raise ValueError(f"fewer than {args.min_samples} samples")
    except ValueError as error:
        return write_failure(root, str(error))

    required = {"zmp_x", "zmp_y", "xmin", "xmax", "ymin", "ymax", "com_x", "com_y", "com_z",
                "target_x", "target_y", "target_z", "mpc_ok", "wbc_ok", "mpc_ms", "wbc_ms"}
    missing = sorted(required - diagnostics.keys())
    if missing:
        return write_failure(root, f"diagnostics.csv missing columns: {missing}")

    import matplotlib.pyplot as plt

    plt.figure()
    plt.plot(diagnostics["zmp_x"], diagnostics["zmp_y"], label="WBC ZMP")
    stride = max(1, len(diagnostics["time"]) // 20)
    for index in range(0, len(diagnostics["time"]), stride):
        x0, x1 = diagnostics["xmin"][index], diagnostics["xmax"][index]
        y0, y1 = diagnostics["ymin"][index], diagnostics["ymax"][index]
        plt.plot([x0, x1, x1, x0, x0], [y0, y0, y1, y1, y0], "k-", alpha=.12)
    plt.axis("equal"); plt.xlabel("x [m]"); plt.ylabel("y [m]"); plt.legend(); plt.grid()
    plt.savefig(root / "01_zmp_trajectory.png", dpi=160); plt.close()

    error = np.sqrt(sum((diagnostics[f"com_{axis}"] - diagnostics[f"target_{axis}"]) ** 2 for axis in "xyz"))
    plt.figure(); plt.plot(diagnostics["time"], error); plt.axhline(.05, color="r", ls="--")
    plt.xlabel("time [s]"); plt.ylabel("CoM tracking error [m]"); plt.grid()
    plt.savefig(root / "02_tracking_error.png", dpi=160); plt.close()

    plt.figure()
    for key in [key for key in torques if key != "time"]:
        plt.plot(torques["time"], torques[key], lw=.7)
    plt.xlabel("time [s]"); plt.ylabel("torque [Nm]"); plt.grid()
    plt.savefig(root / "03_joint_torques.png", dpi=160); plt.close()

    plt.figure(); plt.plot(diagnostics["time"], diagnostics["fr_z"], label="right Fz")
    plt.plot(diagnostics["time"], diagnostics["fl_z"], label="left Fz")
    plt.xlabel("time [s]"); plt.ylabel("contact force [N]"); plt.legend(); plt.grid()
    plt.savefig(root / "04_contact_forces.png", dpi=160); plt.close()

    finite = all(np.isfinite(values).all() for values in diagnostics.values()) and all(np.isfinite(values).all() for values in torques.values())
    inside = ((diagnostics["zmp_x"] >= diagnostics["xmin"] - .005) &
              (diagnostics["zmp_x"] <= diagnostics["xmax"] + .005) &
              (diagnostics["zmp_y"] >= diagnostics["ymin"] - .005) &
              (diagnostics["zmp_y"] <= diagnostics["ymax"] + .005))
    friction = []
    for side in ("r", "l"):
        normal = np.maximum(diagnostics[f"f{side}_z"], 0.)
        friction.extend([np.abs(diagnostics[f"f{side}_x"]) <= args.mu * normal + .5,
                         np.abs(diagnostics[f"f{side}_y"]) <= args.mu * normal + .5])
    limits = [float(joint.find("limit").get("effort")) for joint in ET.parse(args.urdf).getroot().findall("joint")
              if joint.get("type") in ("revolute", "continuous", "prismatic")]
    torque_values = np.column_stack([torques[key] for key in torques if key != "time"])
    metrics = {
        "samples": int(len(diagnostics["time"])),
        "zmp_inside_ratio": float(inside.mean()),
        "com_rms_error_m": float(np.sqrt(np.mean(error ** 2))),
        "mpc_success_ratio": float(np.mean(diagnostics["mpc_ok"] > .5)),
        "wbc_success_ratio": float(np.mean(diagnostics["wbc_ok"] > .5)),
        "mpc_p95_ms": float(np.percentile(diagnostics["mpc_ms"], 95)),
        "wbc_p95_ms": float(np.percentile(diagnostics["wbc_ms"], 95)),
    }
    if all(key in diagnostics for key in ("base_roll", "base_pitch", "omega_x", "omega_y", "omega_z")):
        angular_speed = np.sqrt(diagnostics["omega_x"] ** 2 + diagnostics["omega_y"] ** 2 + diagnostics["omega_z"] ** 2)
        metrics.update({
            "max_abs_roll_rad": float(np.max(np.abs(diagnostics["base_roll"]))),
            "max_abs_pitch_rad": float(np.max(np.abs(diagnostics["base_pitch"]))),
            "angular_speed_p95_rad_s": float(np.percentile(angular_speed, 95)),
        })
    foot_columns = ("r_foot_x", "r_foot_y", "l_foot_x", "l_foot_y")
    if all(key in diagnostics for key in foot_columns):
        foot_separation = np.hypot(diagnostics["l_foot_x"] - diagnostics["r_foot_x"],
                                   diagnostics["l_foot_y"] - diagnostics["r_foot_y"])
        metrics["min_foot_separation_m"] = float(np.min(foot_separation))
    checks = {
        "all_values_finite": bool(finite),
        "zmp_inside_ratio>=0.99": metrics["zmp_inside_ratio"] >= .99,
        "com_rms_error<0.05m": metrics["com_rms_error_m"] < .05,
        "torque_within_urdf": bool(torque_values.shape[1] == len(limits) and np.all(np.abs(torque_values) <= np.asarray(limits) + 1e-3)),
        "friction_pyramid": bool(np.all(friction)),
        "mpc_success_ratio>=0.99": metrics["mpc_success_ratio"] >= .99,
        "wbc_success_ratio>=0.99": metrics["wbc_success_ratio"] >= .99,
        "mpc_p95_within_budget": metrics["mpc_p95_ms"] < args.mpc_budget_ms,
        "wbc_p95_within_budget": metrics["wbc_p95_ms"] < args.wbc_budget_ms,
    }
    if "max_abs_pitch_rad" in metrics:
        checks.update({
            "max_abs_roll<0.45rad": metrics["max_abs_roll_rad"] < .45,
            "max_abs_pitch<0.35rad": metrics["max_abs_pitch_rad"] < .35,
            "angular_speed_p95<2rad/s": metrics["angular_speed_p95_rad_s"] < 2.,
        })
    if "min_foot_separation_m" in metrics:
        checks["min_foot_separation>=0.09m"] = metrics["min_foot_separation_m"] >= .09
    if "safety_stop" in diagnostics:
        metrics["safety_stop_count"] = int(np.count_nonzero(diagnostics["safety_stop"] > .5))
        checks["safety_stop_not_triggered"] = metrics["safety_stop_count"] == 0
    summary = {"result": "PASS" if all(checks.values()) else "FAIL", "checks": checks, "metrics": metrics}
    (root / "validation_summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(json.dumps(summary, indent=2))
    return 0 if summary["result"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
