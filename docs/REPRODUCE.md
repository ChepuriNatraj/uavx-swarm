# Reproducing the Stage 2 runs on a clean machine

Everything the swarm needs is inside one Docker image, `sky_sprinters/uavx-swarm:<tag>`, where the tag is the git commit it was built from. It is built `FROM` the organizers' image `theamanansari/meity-uav-challenge`, pinned by digest, and adds:

- the organizers' 1 km forest world and uavsim tree (`meity_grand_challenge` commit recorded in `/workspace/test/stage2/SOURCE.txt`),
- our swarm code in `/workspace/test/stage2`,
- our vehicle `iris_cam3wide_fixed` (Iris with a fixed Camera Module 3 Wide, see `docs/HARDWARE.md`) in the uavsim registry,
- the Gazebo Fuel tree models, so nothing is downloaded while flying,
- a check that the Python packages are the ones we flew with (`requirements.txt`, the build fails if they differ).

## What you need on the machine

- Linux with Docker (the image is about 18 GB on disk, so keep 25 GB free).
- An NVIDIA GPU with the driver and the NVIDIA Container Toolkit, so that `docker run --gpus all` works. Check with `docker run --rm --gpus all ubuntu nvidia-smi`. `run_case.sh` also passes `NVIDIA_DRIVER_CAPABILITIES=all` and mounts the host's `/usr/share/glvnd/egl_vendor.d/10_nvidia.json`, so Gazebo renders the drone cameras on the GPU. Without that file it prints a warning, and the simulator can run 100 times slower because the cameras are rendered on the CPU. If the file is somewhere else on your machine, set `EGL_VENDOR=<path>`.
- 16 CPU cores and 32 GB of RAM for the 21-drone mission.
- No internet after the image is on the machine.

## 1. Get the image

Download the saved tar from Google Drive and load it:

**Docker image download: https://drive.google.com/drive/folders/1kg0qY7PM1xwki7GFWbn0CnhEy1l9bCEB**

| File | Size | SHA-256 |
|---|---|---|
| `uavx-swarm-c48e777.tar.gz` | 5.2 GB (about 18 GB once loaded) | `55f25b57ad318134460c2e5e6d191c08fe3aad84f811784b6b8ec8593141a25e` |
| `uavx-swarm-c48e777.tar.gz.sha256` | checksum file | |
| `run_case.sh` | same as `docker/run_case.sh` | |

It holds `sky_sprinters/uavx-swarm:c48e777` and `sky_sprinters/uavx-swarm:latest`, built from commit c48e777 of this branch. Download it, then check and load it:

```
sha256sum -c uavx-swarm-c48e777.tar.gz.sha256
docker load -i uavx-swarm-c48e777.tar.gz
```

The saved file holds the image under two tags, its commit tag and `latest`; the commands below use `latest`. If your machine already has an older `sky_sprinters/uavx-swarm:latest`, pass the commit tag instead: `IMAGE=sky_sprinters/uavx-swarm:<tag> ./docker/run_case.sh ...`.

or build it (needs the organizers' image locally and a checkout of their `meity_grand_challenge` tree with `uavsim/build` compiled; the oak and pine tree models come from `assets/fuel_cache/` in this repository):

```
ORG_TREE=<meity_grand_challenge checkout> ./docker/build.sh
```

The image is tagged with the git commit of this repository, or `local` when the folder is not a git checkout. `FUEL_CACHE=<folder>` uses another Gazebo Fuel cache.

## 2. Fast check, no GPU and no simulator

```
docker run --rm --network none --entrypoint "" sky_sprinters/uavx-swarm:latest bash -c 'cd /workspace/test/stage2 && python3 -c "import swarm.drone.agent, swarm.gcs.gcs_node, swarm.environment.radio_node; from swarm.common.config import Settings; print(\"swarm code loads\")"'
```

Expect `swarm code loads` within a few seconds.

## 3. One flown mission

```
OUT_DIR=$HOME/uavx_results ./docker/run_case.sh demo1 17
```

Arguments: a label (letters, digits, `_ . -`) and the seed (the seed fixes where the 10 sites appear). Extra `KEY=VAL` words:

- `T_MAX=`, `R_SAFE=`, `R_COMM=` rewrite those lines of `test/params.yaml` inside the container (without them the mission uses the `test/params.yaml` of the organizers' tree the image was built from).
- `VEHICLES=N` sets the drone count (default 21, from `src/swarm/common/mission_config.json`).
- Anything else is passed to the mission as an environment variable.

Environment: `CPUS=16` limits the container to 16 cores, `GPUS` picks GPUs (default all), `PANEL_PORT` sets the host port of the control panel (default 8047, `0` runs with no network and no panel).

The script starts a container named `uavx_run_<label>`, brings the world up, flies the mission, scores it and copies the results out with `docker cp`. It refuses to start if that container name or the output folder already exists, and it only removes the container it created.

## 4. Control panel while it flies

Open http://127.0.0.1:8047/ once the script prints "world is up". Kill a drone, switch a drone's radio off and on, set the bit error rate or change R_COMM. The README in the repository root lists what each control does.

## 5. Where the results appear

Under `$OUT_DIR/<label>/`:

- `<label>_<timestamp>/` the run folder: GCS log and state, per-drone logs and flight rows, radio log, `panel/` command log, `ground_truth.json`, `params.yaml`, `fleet.yaml`, `SOURCE.txt` and `score.json` from `score_swarm.py`.
- `uavsim_runs/<team>_<UTC>.tar.gz` the organizers' own run archive (true poses at 10 Hz, ground truth, scenario), written and checksummed by `uavsim down`; its sha256 is printed at the end of `down.log`. This is the file the organizers ask for with every run.
- `<label>_<timestamp>/team_log/` our mission log in JSON Lines as `docs/LOGGING.md` of uavsim asks: `mission_log.jsonl` holds the `mission` start and end records and one `report` record per site (`marker_id`, `image`, `vehicles` in relay order, `sim_time`); `comms_log.jsonl` holds the `comms` records (`from`, `to`, `type`, `summary`). The report images are in `<label>_<timestamp>/gcs/images/`.
- `score.log` the scorer's printed summary; read this first.
- `prep.log`, `up.log`, `mission.log`, `down.log`, `post.log` the step logs.

## 6. How long it takes

The simulator runs slower than real time because ArduPilot and Gazebo step together, one physics step at a time, for all 21 drones. On our machine a 21-drone mission ran at 0.07 to 0.135 times real time; limited to 16 cores (`CPUS=16`) it started at 0.087. The mission lasts 2,700 s of sim time at most (drones recalled about 1,935 s, all landed by 2,700 s), so plan on 6 to 10 hours of wall time per mission, and run one heavy mission at a time.

If the disk or the machine stalls for under a minute, wait; do not kill the run. The mission and every drone stop by themselves after 24 hours of wall time (`SWARM_WALL_LIMIT_S`, `AGENT_WALL_LIMIT_S`, in seconds).
