"""Fills docs/README.template.md with numbers from the exported study JSON and writes README.md.

Run after tools/export_web_data.py:  python3 tools/render_readme.py <site data folder> <site url>
"""

import json
import re
import sys
from pathlib import Path

# Persistence (0.1 s) plus three motor time constants: a rotor detected later than this was idle when it stopped.
LOADED_DETECTION_BOUND_S = 0.25


def main(data_folder, site_url):
    studies = json.loads((Path(data_folder) / "evtol-studies.json").read_text())
    monte_carlo = studies["monteCarlo"]
    robustness = {(row[0], row[1]): row for row in studies["robustness"]["summary"]}
    failure_rows = studies["failureMap"]["rows"]
    loaded = [
        row[5] for row in failure_rows if row[5] is not None and row[5] <= LOADED_DETECTION_BOUND_S
    ]
    latent = [row for row in failure_rows if row[5] is None or row[5] > LOADED_DETECTION_BOUND_S]
    worst = max(monte_carlo["cases"], key=lambda case: case["altitudeLoss"])

    values = {
        "SITE_URL": site_url,
        "YAW_AUTHORITY": f"{studies['layout']['chosenYawAuthority']:.2f}",
        "NOMINAL_ALT": f"{studies['nominalMetrics']['maximumAltitudeDeviation_m']:.2f}",
        "MC_SUCCESS": str(monte_carlo["successes"]),
        "MC_COUNT": str(monte_carlo["count"]),
        "MC_LOW": f"{monte_carlo['wilson95'][0] * 100:.1f}",
        "MC_HIGH": f"{monte_carlo['wilson95'][1] * 100:.1f}",
        "MC_WORST": f"{worst['altitudeLoss']:.2f}",
        "DETECT_MIN": f"{min(loaded):.2f}",
        "DETECT_MAX": f"{max(loaded):.2f}",
        "LATENT_COUNT": str(len(latent)),
        "FAILURE_CASES": str(len(failure_rows)),
        "LATENT_LOSS": f"{max((row[3] for row in latent), default=0):.2f}",
        "INDI_PITCH": f"{robustness[(2, 1)][3]:.2f}",
        "NDI_PITCH": f"{robustness[(2, 2)][3]:.2f}",
        "INDI_MF_NOMINAL": f"{robustness[(1, 1)][2]:.2f}",
        "INDI_MF_ERROR": f"{robustness[(2, 1)][2]:.2f}",
        "BANDWIDTH": f"{studies['bandwidth']['bandwidth']:.1f}",
        "PHASE_DELAY": f"{studies['bandwidth']['phaseDelay'] * 1000:.0f}",
    }
    template = Path("docs/README.template.md").read_text()
    rendered = re.sub(r"\{\{(\w+)\}\}", lambda match: values[match.group(1)], template)
    Path("README.md").write_text(rendered)
    print("wrote README.md")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else "(add the portfolio URL here)")
