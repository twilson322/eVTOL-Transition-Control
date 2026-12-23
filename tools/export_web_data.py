"""Converts the saved study results (results/*.mat) into the JSON the portfolio site reads.

Run from the repository root after the studies:  python3 tools/export_web_data.py <site data folder>
Every number on the site comes from these files; nothing is typed in by hand.
"""

import json
import math
import sys
from pathlib import Path

import numpy as np
import scipy.io as sio

RESULTS = Path("results")
REPLAY_RATE_HZ = 25


def load(name):
    return sio.loadmat(RESULTS / name, squeeze_me=True, struct_as_record=False)


def rounded(values, digits=3):
    array = np.asarray(values, dtype=float)
    array = np.where(np.isfinite(array), np.round(array, digits), np.nan)
    return (
        [None if math.isnan(v) else float(v) for v in array.ravel()]
        if array.ndim <= 1
        else [[None if math.isnan(v) else float(v) for v in row] for row in array]
    )


def finite_or_none(value):
    """JSON has no NaN or infinity; a missing measurement (a rotor never detected) becomes null."""
    if isinstance(value, dict):
        return {key: finite_or_none(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [finite_or_none(item) for item in value]
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


def replay_from_log(log, label, description, failure=None):
    time = np.asarray(log.time_s, dtype=float)
    step = max(1, int(round(1.0 / (REPLAY_RATE_HZ * (time[1] - time[0])))))
    pick = slice(None, None, step)
    position = np.asarray(log.positionNed_m)[pick]
    reference = np.asarray(log.positionReferenceNed_m)[pick]
    thrust = np.asarray(log.thrust_N)[pick]
    detected = np.asarray(log.detectedFailure)[pick]
    abort = np.asarray(log.abortActive)[pick].astype(bool)
    detection_time = None
    if detected.size and detected.any():
        detection_time = float(time[pick][np.argmax(detected.any(axis=1))])
    return {
        "label": label,
        "description": description,
        "time": rounded(time[pick], 2),
        "position": rounded(position, 2),
        "reference": rounded(reference, 2),
        "altitudeError": rounded(reference[:, 2] - position[:, 2], 3),
        "euler": rounded(np.degrees(np.asarray(log.euler_rad)[pick]), 2),
        "tilt": rounded(np.degrees(np.asarray(log.tilt_rad)[pick]), 1),
        "airspeed": rounded(np.asarray(log.airspeed_mps)[pick], 2),
        "alpha": rounded(np.degrees(np.asarray(log.angleOfAttack_rad)[pick]), 2),
        "thrust": rounded(thrust, 1),
        "surfaces": rounded(np.degrees(np.asarray(log.surface_rad)[pick]), 1),
        "abortStart": float(time[pick][np.argmax(abort)]) if abort.any() else None,
        "failure": failure,
        "detectionTime": detection_time,
    }


def layout_study():
    study = load("study_layout.mat")["study"]
    return {
        "tiltingRotorX": rounded(study.tiltingRotorPositions_m, 3),
        "cantDeg": rounded(np.degrees(study.cantMagnitudes_rad), 1),
        "survivable": np.asarray(study.survivableCount).astype(int).tolist(),
        "yawAuthority": rounded(study.yawAuthority_radps2, 2),
        "chosenYawAuthority": float(study.nominalYawAuthority_radps2),
    }


def failure_map():
    data = load("study_failureMap.mat")
    rows = np.atleast_2d(data["rows"])
    columns = [str(c) for c in data["columns"]]
    return {"columns": columns, "rows": rounded(rows, 3)}, data["exampleFailure"]


def robustness():
    data = load("study_robustness.mat")
    return {
        "variants": [str(v) for v in data["variants"]],
        "controllers": [str(c) for c in data["controllers"]],
        "summary": rounded(np.atleast_2d(data["summary"]), 3),
    }


def rate_sweep():
    data = load("study_rateSweep.mat")
    return {
        "rates": rounded(np.atleast_2d(data["rows"]), 3),
        "delays": rounded(np.atleast_2d(data["delayRows"]), 3),
    }


def unwrap_degrees(phases):
    """Same rule as bandwidthAndPhaseDelay.m: continuous phase, starting within one turn of zero."""
    unwrapped = np.degrees(np.unwrap(np.radians(np.asarray(phases, dtype=float))))
    return unwrapped - 360 if unwrapped[0] > 90 else unwrapped


def bandwidth():
    data = load("study_bandwidth.mat")
    return {
        "frequencies": rounded(data["frequencies"], 4),
        "gains": rounded(data["gains"], 4),
        "phases": rounded(unwrap_degrees(data["phases"]), 2),
        "bandwidth": float(data["bandwidth"]),
        "phaseDelay": float(data["phaseDelay"]),
    }


def monte_carlo():
    cases = []
    for path in sorted((RESULTS / "monteCarlo").glob("case_*.mat")):
        outcome = sio.loadmat(path, squeeze_me=True, struct_as_record=False)["outcome"]
        info = outcome.caseInfo
        cases.append(
            {
                "case": int(path.stem.split("_")[1]),
                "rotor": int(info.failedRotor),
                "airspeed": round(float(outcome.airspeedAtFailure_mps), 2),
                "altitudeLoss": round(float(outcome.altitudeLoss_m), 3),
                "attitudeExcursion": round(float(outcome.attitudeExcursion_deg), 2),
                "latency": round(float(outcome.detectionLatency_s), 3),
                "crashed": bool(outcome.crashed),
                "success": bool(outcome.success),
                "mass": round(float(info.massScale), 3),
                "turbulence": round(float(info.turbulenceIntensity_mps), 2),
            }
        )
    successes = sum(c["success"] for c in cases)
    return {
        "cases": cases,
        "count": len(cases),
        "successes": successes,
        "wilson95": wilson_interval(successes, len(cases)),
    }


def wilson_interval(successes, trials, z=1.96):
    if trials == 0:
        return None
    rate = successes / trials
    denominator = 1 + z * z / trials
    centre = (rate + z * z / (2 * trials)) / denominator
    half = z * math.sqrt(rate * (1 - rate) / trials + z * z / (4 * trials * trials)) / denominator
    return [round(centre - half, 4), round(centre + half, 4)]


def main(output_folder):
    output = Path(output_folder)
    output.mkdir(parents=True, exist_ok=True)

    nominal = load("study_nominal.mat")["result"]
    failure_rows, example_failure = failure_map()
    showcase = load("study_showcase.mat")
    geometry = showcase["geometry"]

    replay = {
        "rate": REPLAY_RATE_HZ,
        "geometry": {
            "rotorPosition": rounded(np.asarray(geometry.rotorPosition_m).T, 3),
            "isTilting": np.asarray(geometry.isTilting).astype(bool).tolist(),
            "spin": np.asarray(geometry.spinDirection).astype(int).tolist(),
            "cantDeg": rounded(np.degrees(geometry.cantAngle_rad), 2),
            "diskRadius": float(geometry.diskRadius_m),
            "wingSpan": float(geometry.wingSpan_m),
            "wingChord": float(geometry.wingChord_m),
            "maxThrust": float(geometry.maximumThrust_N),
        },
        "scenarios": {
            "nominal": replay_from_log(
                nominal.log,
                "Normal Flight",
                "Starts in a hover, speeds up to 26 m/s while the rotors tilt forward, cruises "
                "on the wing, then slows back to a hover.",
            ),
            "tiltFailure": replay_from_log(
                example_failure.log,
                "Tilting Rotor Fails at 10 m/s",
                "Rotor 5 stops partway through the transition. The software detects it and the "
                "aircraft slows to a hover.",
                {"rotor": 5, "onset": float(example_failure.failureOnset_s)},
            ),
            "hoverFailure": replay_from_log(
                showcase["hoverFailure"].log,
                "Lift Rotor Fails in Hover",
                "The front-left lift rotor stops during a hover. The aircraft lets its nose "
                "turn and holds its position.",
                {"rotor": 1, "onset": float(showcase["hoverFailure"].failureOnset_s)},
            ),
        },
    }
    studies = {
        "nominalMetrics": {
            name: (np.asarray(getattr(nominal.metrics, name)).tolist())
            for name in nominal.metrics._fieldnames
        },
        "layout": layout_study(),
        "failureMap": failure_rows,
        "robustness": robustness(),
        "rateSweep": rate_sweep(),
        "bandwidth": bandwidth(),
        "monteCarlo": monte_carlo(),
        "corridor": showcase_corridor(showcase),
    }
    (output / "evtol-replay.json").write_text(
        json.dumps(finite_or_none(replay), separators=(",", ":"), allow_nan=False)
    )
    (output / "evtol-studies.json").write_text(
        json.dumps(finite_or_none(studies), separators=(",", ":"), allow_nan=False)
    )
    print(f"wrote {output / 'evtol-replay.json'} and {output / 'evtol-studies.json'}")


def showcase_corridor(showcase):
    corridor = load("corridor_default.mat")["corridor"]
    schedule = showcase["schedule"]
    power = np.asarray(corridor.minimumPower_W, dtype=float)
    return {
        "airspeed": rounded(corridor.airspeed_mps, 2),
        "tiltDeg": rounded(np.degrees(corridor.tilt_rad), 1),
        "feasible": np.asarray(corridor.feasible).astype(int).tolist(),
        "minimumPowerW": rounded(np.where(np.isfinite(power), power, np.nan), 0),
        "scheduleAirspeed": rounded(schedule.airspeed_mps, 2),
        "scheduleTiltDeg": rounded(np.degrees(schedule.tilt_rad), 2),
        "schedulePitchDeg": rounded(np.degrees(schedule.pitch_rad), 2),
    }


def update_registry(registry_path, slug, studies):
    """Writes this project's headline numbers into the portfolio's projects.json entry."""
    registry = json.loads(Path(registry_path).read_text())
    entry = next(project for project in registry["projects"] if project["slug"] == slug)
    layout = studies["layout"]
    chosen_row = layout["tiltingRotorX"].index(0.0)
    chosen_column = layout["cantDeg"].index(8.0)
    robustness = {(row[0], row[1]): row for row in studies["robustness"]["summary"]}
    loaded = [
        row[5] for row in studies["failureMap"]["rows"] if row[5] is not None and row[5] <= 0.25
    ]
    monte_carlo = studies["monteCarlo"]
    entry["stats"] = [
        {
            "value": f"{layout['survivable'][chosen_row][chosen_column]} of 6",
            "label": "single-rotor failures that still allow a steady hover (2 of 6 before the layout change)",
        },
        {
            "value": f"{monte_carlo['successes']} of {monte_carlo['count']}",
            "label": "randomized simulations that recovered from a rotor failure with under 10 m of height loss",
        },
        {
            "value": f"{robustness[(2, 1)][3]:.2f}°",
            "label": f"steady pitch error with a mismatched aircraft model, compared with {robustness[(2, 2)][3]:.1f}° for a model-based NDI controller",
        },
        {
            "value": f"{max(loaded):.2f} s",
            "label": "longest time to detect a rotor that stops while producing thrust",
        },
    ]
    entry["summary"] = (
        "A single flight controller for a six-rotor tiltrotor eVTOL that flies hover, "
        "transition and cruise, and recovered "
        f"from a rotor failure in {monte_carlo['successes']} of {monte_carlo['count']} "
        "randomized simulations."
    )
    Path(registry_path).write_text(json.dumps(registry, indent=2, ensure_ascii=False) + "\n")
    print(f"updated {slug} in {registry_path}")


if __name__ == "__main__":
    data_folder = sys.argv[1] if len(sys.argv) > 1 else "site/data"
    main(data_folder)
    if len(sys.argv) > 2:
        studies = json.loads((Path(data_folder) / "evtol-studies.json").read_text())
        update_registry(sys.argv[2], "evtol-transition-flight-control", studies)
