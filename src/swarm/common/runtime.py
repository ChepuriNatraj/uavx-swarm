import json
import os
from pathlib import Path

import yaml

from .config import settings_from_params
from .geometry import Geometry

HERE = Path(__file__).resolve().parent
MANIFEST = Path(os.environ.get("UAVSIM_MANIFEST", "/tmp/uavsim/rescue/manifest.json"))
PARAMS = Path(os.environ.get("SWARM_PARAMS", str(HERE.parent.parent.parent / "params.yaml")))


def read_mission(manifest_path=MANIFEST, params_path=PARAMS, overrides=None):
    manifest = json.loads(Path(manifest_path).read_text())
    params = yaml.safe_load(Path(params_path).read_text())
    pads = [(v["spawn"]["enu"][0], v["spawn"]["enu"][1]) for v in manifest["vehicles"]]
    extent = tuple(manifest["roi"]["mission_extent_enu"])
    over = dict(overrides or {})
    if "gcs" in over:
        gcs = tuple(over.pop("gcs"))
    else:
        gcs = tuple(manifest["gcs"]["pose_enu"][:2])
    settings = settings_from_params(params, pads, gcs, extent, over=over)
    return settings, Geometry(settings), manifest, over


def load_runtime():
    env = os.environ.get("SWARM_CONFIG")
    settings, geometry, manifest, over = read_mission(overrides=json.loads(env) if env else None)
    if not os.environ.get("SWARM_CONFIG_QUIET"):
        os.environ["SWARM_CONFIG_QUIET"] = "1"
        print(f"swarm settings for R_COMM {settings.r_comm:g} m from {PARAMS} and {MANIFEST}; overrides {json.dumps(over, sort_keys=True)}", flush=True)
    return settings, geometry, manifest
