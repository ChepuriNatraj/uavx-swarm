# UAV-X Stage 2: search-and-rescue drone swarm (Sky Sprinters)

Our entry for the PUSHPAK Grand Challenge 2026, GC-1 "UAV-X: Resilient BVLOS Swarm Challenge", Stage 2. It runs in the organizers' simulator (Gazebo with ArduPilot) and is delivered as one Docker image.

> **Docker image (5.2 GB, commit c48e777):** https://drive.google.com/drive/folders/1kg0qY7PM1xwki7GFWbn0CnhEy1l9bCEB (see [Step 1: get the image](#step-1-get-the-image)).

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

- **The arm is sized to the radio.** The GCS works out from `R_COMM` and `R_SAFE` how many drones the arm needs and how far apart they fly. With a radio range of 100 m it uses 13 drones that reach every corner of the forest; with a shorter range it needs more drones to reach as far.
- **The fleet is sized to the radio too.** Unless `VEHICLES` is given, `run_case.sh` picks enough drones for an arm that reaches the far corner plus battery spares, capped at the number of pads the organizers' site offers (24 today, a 4 x 6 grid). That gives 21 drones at 100 m and above and 24 at 75 m and 50 m.
- **The sweep starts at once.** At every radio range the arm starts sweeping as soon as the first drone is in place, and the rest join at the GCS end while it moves, so the forest is searched from the first minute.
- **Every drone does two jobs.** It looks at the ground below it, and it passes on the messages of the drones further out. Because the chain that searches is also the chain that carries messages, a site found anywhere on the arm is reported to the GCS at once, hop by hop.
- **Batteries are rotated.** Before a drone runs low, a fresh one takes off and joins the arm next to the GCS, everyone moves one place outward, and the drone with the least battery flies home, lands, and can fly again later.
- **Lost drones are replaced.** If a drone stops answering, its neighbours notice within a few seconds, the arm closes the gap, and a spare takes off. If a relay in the corridor is lost and the drones beyond it can no longer reach the GCS, the next drone out flies back into the empty relay slot itself instead of waiting for the spare, so the arm reconnects in seconds.
- **Reports are not lost.** A drone that finds a site while it is cut off keeps the report and delivers it when the chain is whole again.
- **Each drone keeps itself safe.** It checks its own spacing, the edge of the flight area and its battery, even when it cannot hear the GCS.
- **The search goes on until every site is found.** The swarm is not called home at a fixed time. It keeps sweeping, with batteries rotated as usual, until all ten sites have been reported with pictures, and only then brings the drones home one at a time. See "Search until every site is found" below.

## Drone roles and what happens when one fails

No drone is built for one job. Every drone is the same, and its role comes from where it is: its place in the arm, or what it is doing outside the arm. Roles move between drones all the time: when a fresh drone joins at the GCS end, everyone moves one place outward, and when a drone is lost, the next one takes its place. The names are defined in `src/swarm/common/roles.py`. The GCS log, each drone's log, the control panel and the fast-sim kill records all use these names.

| Role | Where / what | Job | Who notices a failure | What happens when it fails |
|---|---|---|---|---|
| **Root** | first arm slot, next to the GCS | every report and plan passes through it | the GCS, after a few seconds of silence | removed from the arm; the next drone becomes root; a spare takes off and joins at the root |
| **Gate relay** | arm slots over the gap between the GCS and the forest edge | carry messages into the forest | its inner neighbour | removed; outer drones close the gap inward; a spare joins at the root |
| **Searcher** | arm slots inside the forest | sweep their camera strip and relay reports toward the root | its inner neighbour | removed; the remaining slots spread over the arm; a spare joins at the root |
| **Tip** | last arm slot | covers the far end of the arm | its inner neighbour | removed; the next drone inward becomes the tip; a spare joins at the root |
| **Survivor guard** | the arm drone nearest a survivor marker (added on top of its slot role) | holds over the survivor while the arm pauses | the GCS | the nearest remaining slot takes over the hold; if none is in reach, the arm resumes the sweep |
| **Spare** | charged drone on its pad | waits to replace a lost or low-battery drone | the GCS | left out; the next spare is used |
| **Joiner** | spare cleared for take-off | flies out and joins at the root | the GCS | marked faulty after 80 s without joining; another spare is cleared |
| **Leaver** | arm drone told to go home (battery or mission end) | climbs out of the arm and flies home | the GCS | removed if it does not confirm within 45 s |
| **Returning** | flying home, holding or landing | lands in turn through the landing queue | the GCS landing queue | its hold point and landing slot are freed for the next drone |
| **Emergency** | emergency landing, divert or navigation loss | lands safely on its own | its own failsafe | already out of the arm; the arm was repaired as for its old role |
| **Lost** | crashed, killed or presumed lost | none | the GCS | kept out of every plan until it reports from its pad again |

A drone logs `my role is now tip (slot 13 of 13)` whenever its role in the arm changes. The GCS logs `drone 7 is now the root (was drone 4)`, and a removal reads `drone 12 (tip) removed from the arm: ...; the next drone inward becomes tip, a spare joins at the root`.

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

The ready-made image is on Google Drive (it is too large for GitHub, which refuses files over 100 MB):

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

`demo1` is a name for the run and `17` is the seed that decides where the ten sites appear. The script starts the simulator, flies the whole mission (21 drones at the default radio range of 100 m), lands them, scores the run and copies the results to `./uavx_results/demo1/`.

The mission values come from the organizers' `test/params.yaml`. To try other values without editing that file, add them to the command:

```
./docker/run_case.sh demo2 17 R_COMM=75 R_SAFE=25 T_MAX=20 VEHICLES=21
```

A mission lasts until every site is found, at most 7,200 seconds of simulated time (see "Search until every site is found" below). The simulator runs slower than real time, so expect 6 to 10 hours on the machine above, and fly one mission at a time.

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
- **The number of drones**, with `VEHICLES=N` (up to the number of pads on the organizers' site, 24 today). Without it the fleet is sized from the radio range.
- **Failures during the flight**, from the control panel.

## Search until every site is found

The swarm keeps searching until all ten sites have been reported with their pictures; then the GCS calls the drones home one at a time, lowest battery first. During the search, batteries keep being rotated as usual, so no drone flies longer than its battery allows.

If a site is never found (for example because a short radio range keeps the arm from reaching it), a backstop calls the drones home anyway so that every drone is down by 7,200 s of simulated time (`until_found_max_s` in `src/swarm/common/mission_config.json`).

**What this gives.** Our fast simulator (2D flight model and radio, not Gazebo), 10 site layouts per row, with the fleet `run_case.sh` picks on the organizers' 24-pad site. "Safe" means no pair of drones closer than `R_SAFE` (20 m) and no battery emergency landing.

| Radio range | Drones | Condition | Sites reported within 10 s (of 10) | Safe runs (of 10) | Closest pair | Take-offs per run | Latest landing |
|---|---|---|---|---|---|---|---|
| 150 m | 21 | clean radio | 10 | 10 | 23.6 m | 30 | 2,611 s |
| 150 m | 21 | 5 % of bits flipped | 10 | 10 | 23.0 m | 29 | 2,680 s |
| 150 m | 21 | 2 drones lost at 600 s | 10 | 10 | 23.6 m | 31 | 2,976 s |
| 150 m | 21 | GPS error 1 m + gusts 0.8 m/s | 9.7 | 7 | 2.9 m | 34 | 2,904 s |
| 100 m | 21 | clean radio | 10 | 10 | 23.5 m | 38 | 2,892 s |
| 100 m | 21 | 5 % of bits flipped | 10 | 10 | 22.8 m | 39 | 3,270 s |
| 100 m | 21 | 2 drones lost at 600 s | 10 | 10 | 23.2 m | 39 | 2,637 s |
| 100 m | 21 | GPS error 1 m + gusts 0.8 m/s | 7.4 | 0 | 0.4 m | 52 | 6,625 s |
| 75 m | 24 | clean radio | 9.6 | 10 | 23.3 m | 76 | 6,804 s |
| 75 m | 24 | 5 % of bits flipped | 10 | 10 | 23.6 m | 70 | 4,276 s |
| 75 m | 24 | 2 drones lost at 600 s | 9.2 | 9 | 19.5 m | 95 | 6,787 s |
| 75 m | 24 | GPS error 1 m + gusts 0.8 m/s | 5.8 | 0 | 0.1 m | 80 | 6,697 s |
| 50 m | 24 | clean radio | 5.8 | 10 | 22.6 m | 142 | 6,893 s |
| 50 m | 24 | 5 % of bits flipped | 6 | 10 | 23.0 m | 140 | 7,164 s |
| 50 m | 24 | 2 drones lost at 600 s | 5.6 | 10 | 22.4 m | 134 | 6,854 s |
| 50 m | 24 | GPS error 1 m + gusts 0.8 m/s | 4.8 | 0 | 1.4 m | 124 | 6,844 s |

Without noise, with flipped bits or with lost drones, every run is safe except one 75 m run with two drones lost, where a pair came to 19.5 m for 0.8 s. With GPS error and gusts the swarm is not safe: 0 of 10 runs at 100 m and below, 7 of 10 at 150 m (see Known limits). At 100 m and above the search-until-found rule reports every site; the older rule that called everyone home at a fixed time reported 9.2 of 10 at 100 m. At 75 m and 50 m the arm cannot reach the far side, so not every site is found and the search runs to the backstop.

**The cost.** The mission can run past 2,700 s. At 100 m and above most runs still land before it, but with a poor radio or lost drones some do not. At 75 m and 50 m the arm cannot reach every site, so the search runs to the 7,200 s backstop and uses about 70 to 140 take-offs instead of about 30 to 40. To get the older fixed-time return back, pass `SWARM_CONFIG='{"until_found": false}'` to `run_case.sh`.

These are fast-simulator results; Gazebo flights of this behaviour are pending.

## Known limits

We state these plainly so a failed run is not a surprise:

- With a radio range of 50 m the arm cannot reach the far side of the forest, so fewer sites are found.
- GPS error with wind gusts (1 m GPS error and 0.8 m/s gusts in our fast simulator) is not handled well, worst at 100 m and below. Gusts can stretch a link past the radio range for a few seconds, a live drone is then marked lost and sent home, the battery rotation falls out of step, and drones queue for the single landing lane until some make battery emergency landings. GPS error alone is fine. This has not been flown in Gazebo with wind.
- In Gazebo, two drones on their way home sometimes pass closer than 20 m near the corridor gate when one waits for the lane while another arrives; this happened in 4 of 7 recent flights, all on the return leg, never during the search.
- A drone whose battery reads below 90 % at take-off does not trust the battery reading for that flight and uses its flight timer alone to decide when to return.
- With a poor radio, a drone that loses contact for too long lands at an emergency spot in the corridor instead of on its pad.
- A change of radio range in the middle of a flight can upset the formation; changing it before the flight is fine.
- Very small radio ranges (30 m and below) and a separation distance of 40 m at short radio range are not supported.

## More documentation

- [docs/REPRODUCE.md](docs/REPRODUCE.md): every option of the run script, timings, and where each log goes.
- [docs/CODE_LAYOUT.md](docs/CODE_LAYOUT.md): what each source file does.
- [docs/HARDWARE.md](docs/HARDWARE.md): the camera, computer and airframe the simulated drone represents.
