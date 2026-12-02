"""Score same-input FAST-LIVO2 runs against independent simulator truth."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation, Slerp


def read_csv(path):
    return np.atleast_1d(np.genfromtxt(path, names=True, delimiter=",", dtype=None, encoding="utf-8"))


def columns(data, names):
    return np.column_stack([data[name] for name in names])


def sample(time, xyz, rotation, query):
    xyz = np.column_stack([np.interp(query, time, component) for component in xyz.T])
    return xyz, Slerp(time, rotation)(query)


def yaw(rotation):
    forward = rotation.apply([1.0, 0.0, 0.0])
    return float(np.arctan2(forward[1], forward[0]))


def stats(values):
    if not len(values):
        return None
    return {
        "samples": len(values),
        "rmse": np.sqrt(np.mean(values ** 2, axis=0)).tolist(),
        "absolute_p95": np.quantile(np.abs(values), .95, axis=0).tolist(),
        "final": values[-1].tolist(),
    }


def score(label, folder, truth, mount, phases):
    states = read_csv(folder / "keyframes/states.csv")
    states = states[np.char.startswith(states["stage"], "LIO")]
    time = states["stamp_ns"].astype(float) / 1e9
    valid = (time >= truth["t"][0]) & (time <= truth["t"][-1])
    states, time = states[valid], time[valid]
    if not len(states):
        raise ValueError(f"{label}: no native LIO state overlaps independent truth")
    xyz = columns(states, ("x", "y", "z"))
    velocity = columns(states, ("vx", "vy", "vz"))
    orientation = Rotation.from_quat(columns(states, ("qx", "qy", "qz", "qw")))
    base_xyz, base_rotation = sample(
        truth["t"], columns(truth, ("x", "y", "z")),
        Rotation.from_euler("xyz", columns(truth, ("roll", "pitch", "yaw"))), time,
    )
    truth_xyz = base_xyz + base_rotation.apply(mount[:3])
    truth_rotation = base_rotation * Rotation.from_euler("xyz", mount[3:])

    gravity = columns(states, ("gx", "gy", "gz"))[0]
    level, _ = Rotation.align_vectors([[0., 0., -1.]], [gravity / np.linalg.norm(gravity)])
    heading = Rotation.from_euler("z", yaw(truth_rotation[0]) - yaw(level * orientation[0]))
    alignment = heading * level
    shift = truth_xyz[0] - alignment.apply(xyz[0])
    xyz = alignment.apply(xyz) + shift
    velocity = alignment.apply(velocity)
    pos_error = xyz - truth_xyz
    tilt_error = np.degrees(np.arccos(np.clip(np.sum(
        (alignment * orientation).inv().apply([0, 0, 1])
        * truth_rotation.inv().apply([0, 0, 1]), axis=1), -1, 1)))
    matched = states["stage"] == "LIO"
    summary = {
        "run": label, "samples": len(time), "matched_samples": int(matched.sum()),
        "first_s": float(time[0]), "last_s": float(time[-1]),
        "last_matched_s": float(time[matched][-1]) if np.any(matched) else None,
        "matched_fraction": float(matched.mean()),
        "position_xyz_m": stats(pos_error),
        "tilt_deg": stats(tilt_error),
        "maximum_speed_m_s": float(np.linalg.norm(velocity, axis=1).max()),
        "phases": {},
        "alignment_xyzw": alignment.as_quat().tolist(),
        "translation_m": shift.tolist(),
    }
    for phase in phases:
        if "end" not in phase:
            continue
        start, end = phase["start"], phase["end"]
        selected = (time >= start) & (time <= end)
        if not selected.any():
            continue
        axis = np.array([np.cos(phase["axis"]), np.sin(phase["axis"]), 0])
        axial_error = pos_error[selected] @ axis
        truth_axial = truth_xyz[selected] @ axis
        selected_time = time[selected]
        valid_times = time[selected & matched]
        # Coverage uses matched LIO poses near fixed measurement-time checkpoints.
        checkpoints = np.arange(start + .05, end, .1)
        coverage = (np.abs(checkpoints[:, None] - valid_times).min(axis=1) <= .075
                    if len(valid_times) else np.zeros(len(checkpoints), dtype=bool))
        summary["phases"][phase["name"]] = {
            "window_s": [start, end],
            "matched_time_coverage": float(coverage.mean()) if len(coverage) else None,
            "axis_error_m": stats(axial_error),
            "axis_estimated_delta_m": float((xyz[selected][-1] - xyz[selected][0]) @ axis),
            "axis_truth_delta_m": float(truth_axial[-1] - truth_axial[0]),
            "first_abs_1m_s": (float(selected_time[np.abs(axial_error) > 1][0])
                               if np.any(np.abs(axial_error) > 1) else None),
            "maximum_speed_m_s": float(np.linalg.norm(velocity[selected], axis=1).max()),
        }
    return summary, time, xyz, truth_xyz, pos_error, velocity, tilt_error, matched


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("simulation_run", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("replays", nargs="+", type=Path)
    args = parser.parse_args()
    run = args.simulation_run
    truth = read_csv(run / "evaluation/truth.csv")
    truth = truth[np.unique(truth["t"], return_index=True)[1]]
    mount = json.loads((run / "resolved.json").read_text())["frames"]["sim_imu"]
    phases = json.loads((run / "evaluation/mission.json").read_text())["phases"]
    args.output.mkdir(parents=True, exist_ok=True)
    results = []
    figure, axes = plt.subplots(3, 1, figsize=(10, 11))
    for i, replay in enumerate(args.replays):
        label = replay.name
        result, time, xyz, reference, error, velocity, tilt, matched = score(
            label, replay, truth, mount, phases,
        )
        results.append(result)
        if i == 0:
            axes[0].plot(reference[:, 0], reference[:, 1], color="black", label="Independent truth")
        axes[0].plot(xyz[:, 0], xyz[:, 1], label=label)
        axes[1].plot(time, error[:, 1], label=label)
        axes[2].plot(time, velocity[:, 1], label=label)
        data = np.column_stack((time, reference, xyz, error, velocity, tilt, matched))
        np.savetxt(
            args.output / f"{label}_timeline.csv", data, delimiter=",", comments="", fmt="%.9g",
            header="sim_s,truth_x,truth_y,truth_z,x,y,z,error_x,error_y,error_z,vx,vy,vz,tilt_deg,matched_lio",
        )
    axes[0].set(xlabel="World X (m)", ylabel="World Y (m)", aspect="equal")
    axes[1].set(xlabel="Simulation time (s)", ylabel="Branch axis error (m)")
    axes[2].set(xlabel="Simulation time (s)", ylabel="Branch axis velocity (m/s)")
    for axis in axes:
        axis.grid(alpha=.3)
        axis.legend()
    figure.tight_layout()
    figure.savefig(args.output / "ablation.png", dpi=150)
    (args.output / "ablation.json").write_text(json.dumps(results, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
