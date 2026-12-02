# UAV-X Stage 2: search-and-rescue drone swarm (Sky Sprinters)

Our entry for the PUSHPAK Grand Challenge 2026, GC-1 "UAV-X: Resilient BVLOS Swarm Challenge", Stage 2. It runs in the organizers' simulator (Gazebo with ArduPilot) and is delivered as one Docker image.

## What it does

After a disaster, a forest of 1 km by 1 km has to be searched with nobody able to see the aircraft. A ground control station (GCS) stands outside the forest with a fleet of small quadcopters. Sites to find (survivors, wreckage) are marked on the ground and appear at different times during the mission.

The swarm has to:

- find each site with a drone camera;
- get the report and a picture of the site back to the GCS within 10 seconds;
- do this with radios that only reach about 100 m, batteries that last 20 minutes, and drones that must keep 20 m apart;
- keep working when drones are lost, radios drop out or messages are corrupted;
- stay inside the allowed flight area and land every drone on its own pad before the mission ends.

## How it works

![The arm sweeping the forest](assets/images/concept.png)

The drones form one chain, the **arm**, from the GCS into the forest. The arm sweeps across the forest like a windscreen wiper.

- **The arm is sized to the radio.** The GCS works out from `R_COMM` and `R_SAFE` how many drones the arm needs and how far apart they fly. With a radio range of 100 m it uses 13 drones that reach every corner of the forest; with 75 m or 50 m it uses 14 and reaches less far.
- **The sweep starts at once.** At a radio range of 90 m and above the arm starts sweeping as soon as the first drone is in place, and the rest join at the GCS end while it moves, so the forest is searched from the first minute.
- **Every drone does two jobs.** It looks at the ground below it, and it passes on the messages of the drones further out. Because the chain that searches is also the chain that carries messages, a site found anywhere on the arm is reported to the GCS at once, hop by hop.
- **Batteries are rotated.** Before a drone runs low, a fresh one takes off and joins the arm next to the GCS, everyone moves one place outward, and the drone with the least battery flies home, lands, and can fly again later.
- **Lost drones are replaced.** If a drone stops answering, its neighbours notice within a few seconds, the arm closes the gap, and a spare takes off.
- **Reports are not lost.** A drone that finds a site while it is cut off keeps the report and delivers it when the chain is whole again.
- **Each drone keeps itself safe.** It checks its own spacing, the edge of the flight area and its battery, even when it cannot hear the GCS.

## Architecture

![Processes and how they talk](assets/images/architecture.png)

- **Drone agent** (one per drone): reads the camera, detects the markers, flies its place in the arm through the autopilot, and relays messages.
- **Ground station:** plans where the arm sweeps, decides who takes off, who goes home and who may land, and collects the reports.
- **Radio process:** every message between drones and the GCS passes through it, so the radio range, delays, bit errors, and killed or muted drones are applied in one place.
- **Control panel:** a web page for the judges to kill drones and disturb the radio while a mission flies.

More detail on each module is in [docs/CODE_LAYOUT.md](docs/CODE_LAYOUT.md).

## What is in this repository

| Folder | Contents |
|---|---|
| `src/` | the mission software: `swarm/` (drone, GCS, radio and shared code), `panel/` (control panel), `swarm_run.py` (starts everything), `score_swarm.py` (scores a finished run), `plot_swarm.py` (draws a finished run), `fleet_template.yaml` (the fleet description for the simulator) |
| `assets/drone/` | our vehicle for the simulator: an Iris quadcopter with a fixed, downward-looking wide camera |
| `assets/fuel_cache/` | the two tree models the forest world needs, so nothing is downloaded while flying |
| `assets/images/` | the pictures used in this README |
| `docker/` | `Dockerfile`, `build.sh` (builds the image) and `run_case.sh` (flies one mission) |
| `docs/` | [REPRODUCE.md](docs/REPRODUCE.md) (full run instructions), [CODE_LAYOUT.md](docs/CODE_LAYOUT.md), [HARDWARE.md](docs/HARDWARE.md) (the real hardware the simulated drone stands for) |
| `requirements.txt` | the Python packages the image must contain; the build stops if they differ |

Inside the Docker image, `src/` is installed as `/workspace/test/stage2`, next to the organizers' own files.

## What you need

- Linux with Docker and about 25 GB of free disk.
- An NVIDIA GPU with the NVIDIA Container Toolkit (check with `docker run --rm --gpus all ubuntu nvidia-smi`).
- 16 CPU cores and 32 GB of RAM for the 21-drone mission.
- To build the image yourself: the organizers' base image and a checkout of their `meity_grand_challenge` tree with `uavsim/build` compiled.

## Step 1: get the image

Load the image file we supply:

```
docker load -i uavx-swarm-<tag>.tar.gz
```

or build it from this repository:

```
ORG_TREE=<path to meity_grand_challenge> ./docker/build.sh
```

Check that it works (a few seconds, no GPU needed):

```
docker run --rm --network none --entrypoint "" sky_sprinters/uavx-swarm:latest bash -c 'cd /workspace/test/stage2 && python3 -c "import swarm.drone.agent, swarm.gcs.gcs_node, swarm.environment.radio_node; from swarm.common.config import Settings; print(\"swarm code loads\")"'
```

It prints `swarm code loads`.

## Step 2: fly a mission

```
./docker/run_case.sh demo1 17
```

`demo1` is a name for the run and `17` is the seed that decides where the ten sites appear. The script starts the simulator, flies the whole mission with 21 drones, lands them, scores the run and copies the results to `./uavx_results/demo1/`.

The mission values come from the organizers' `test/params.yaml`. To try other values without editing that file, add them to the command:

```
./docker/run_case.sh demo2 17 R_COMM=75 R_SAFE=25 T_MAX=20 VEHICLES=21
```

A mission lasts up to 2,700 seconds of simulated time. The simulator runs slower than real time, so expect 6 to 10 hours on the machine above, and fly one mission at a time.

## Step 3: disturb it from the control panel

When the script prints "world is up", open **http://127.0.0.1:8047/** on the same machine.

| Control | What happens |
|---|---|
| Kill drone N | the drone's motors stop and it falls; the swarm notices and sends a replacement |
| Radio off / on for drone N | the drone keeps flying but sends and hears nothing |
| Bit error rate | flips that share of bits in every radio message from now on |
| R_COMM | changes the radio range from now on |

Every command is saved with its simulation time in the run folder under `panel/`.

## Step 4: read the results

Everything is under `./uavx_results/<name>/`:

| File or folder | What it is |
|---|---|
| `score.log` | the summary: sites found, reports on time, closest pair of drones, landings. Read this first. |
| `uavsim_runs/<team>_<time>.tar.gz` | the organizers' own run archive with the true position of every drone; this is the file the organizers ask for with every run |
| `<run>/team_log/mission_log.jsonl` | our mission log: mission start and end, and one record per reported site with its marker number, picture and the drones that relayed it |
| `<run>/team_log/comms_log.jsonl` | the messages between drones and the GCS |
| `<run>/gcs/images/` | the picture received for each reported site |
| `<run>/score.json` | the full score, including every rule check |

To draw a finished run:

```
python3 src/plot_swarm.py ./uavx_results/demo1/<run folder>
```

![An example flight](assets/images/example_flight.png)

The picture above is a real flight in the organizers' simulator (radio range 100 m, seed 17), flown on 30 November with an earlier build of this code that did not yet have the faster arm and the early sweep start. Left: where each drone flew and which sites were reported. Right: what each drone was doing over time; the gaps are the battery changes on the pads.

## What the judges can change

- **`R_COMM`, `R_SAFE`, `T_MAX_BATTERY`** in `test/params.yaml`, or on the `run_case.sh` command line. The swarm reads them at the start and plans the size of the arm and the number of spares from them.
- **The number of drones**, with `VEHICLES=N` (up to 24).
- **Failures during the flight**, from the control panel.

## Known limits

We state these plainly so a failed run is not a surprise:

- With a radio range of 50 m the arm cannot reach the far side of the forest, so fewer sites are found.
- GPS error and wind are not handled well: landings can miss the pad.
- With a poor radio, a drone that loses contact for too long lands at an emergency spot in the corridor instead of on its pad.
- A change of radio range in the middle of a flight can upset the formation; changing it before the flight is fine.
- Very small radio ranges (30 m and below) and a separation distance of 40 m at short radio range are not supported.

## More documentation

- [docs/REPRODUCE.md](docs/REPRODUCE.md): every option of the run script, timings, and where each log goes.
- [docs/CODE_LAYOUT.md](docs/CODE_LAYOUT.md): what each source file does.
- [docs/HARDWARE.md](docs/HARDWARE.md): the camera, computer and airframe the simulated drone represents.
