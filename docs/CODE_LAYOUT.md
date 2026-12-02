# swarm package layout

The package is split by where the code runs: on a drone, on the ground station (GCS), or in the simulated world around them. Two more folders hold what both sides share. Every `__init__.py` is empty, so a module is always imported by its full path, for example `swarm.drone.formation`.

| Folder | What it holds | Where it runs |
|---|---|---|
| `common/` | settings, derived geometry, state numbers, log writers | drone, ground station and simulator |
| `comms/` | radio frames, messages and the messaging base class | drone and ground station |
| `drone/` | the drone's state machine, its camera geometry and the agent process | drone |
| `gcs/` | the tower's decisions, the sweep plan and the GCS process | ground station |
| `environment/` | the radio channel and the radio process | simulator |

## common/

| Module | What it does | Where it runs |
|---|---|---|
| `states.py` | state numbers and names (pad, takeoff, join, arm, leave, home, hold, final, ...) and the GCS id | everywhere |
| `roles.py` | role names (root, gate relay, searcher, tip, survivor guard, spare, joiner, leaver, returning, emergency, lost), what each does, who watches it and what happens when it fails; `arm_role` and `role_of` name a drone from its arm slot and state | GCS, drone agent, fast sim, panel |
| `config.py` | `Settings` (mission values and tunables, validated at start-up), the pad grid, the drone and GCS radio ranges | everywhere |
| `mission_config.json` | shipped setting values: one base section and one section per R_COMM band; read by `config.py` | everywhere |
| `geometry.py` | `Geometry`: values derived from the settings (sweep path, apron, gates, timing, arm size, hold points, recall time) | everywhere |
| `runtime.py` | reads the organisers' manifest and `params.yaml`, applies `SWARM_CONFIG` overrides, returns settings and geometry | agent and GCS processes |
| `iolog.py` | `Writer`: a background thread that writes files and stdout so a slow disk cannot stall a process | agent, GCS and radio processes |
| `teamlog.py` | `TeamLog` (report log), `CommsLog` (frame log) and `read_path` (relay path of a report) | GCS and radio processes |

## comms/

| Module | What it does | Where it runs |
|---|---|---|
| `codec.py` | frames (Hamming code, CRC, repetition) and the messages Plan, Beacon, Cust, Ack and report | drone and ground station |
| `node.py` | `Node`, the base class of `Drone` and `Tower`: radio health, neighbour table, gossip, custody of reports | drone and ground station |

## drone/

| Module | What it does | Where it runs |
|---|---|---|
| `drone.py` | `Drone`: the state machine core (plan, step, beacon, detection, setpoints, PAD, TAKEOFF, EMERG, LANDED) | drone |
| `formation.py` | JOIN and ARM states: arm slots, arm target, feed-forward, neighbour watch | drone |
| `guards.py` | safety checks: row yield, geofence clamp, path guard, squeeze guard, blocked-above, leave threat, gate yield, hold and divert checks | drone |
| `recovery.py` | dead-neighbour marks, deaf step-off, emergency field (DIVERT) | drone |
| `landing.py` | drone part: LEAVE, HOME, DESCEND, HOLD, FINAL. Tower part: hold points, landing clearances, the landing queue | drone, and ground station for the tower part |
| `camgeom.py` | pixel-to-ground projection with roll, pitch and yaw, and a timed pose history | drone |
| `agent.py` | the agent process, one per drone: MAVLink link to the autopilot, camera and ArUco detection, runs `Drone`, talks to the radio process over UDP. Started with `python -m swarm.drone.agent` | drone |

## gcs/

| Module | What it does | Where it runs |
|---|---|---|
| `tower.py` | `Tower`: membership, root watch, joiner, launches, relief, custody at the GCS; `control` is one decision cycle | ground station |
| `sweep.py` | elastic arm size, survivor pause, corner slow-down, and the sweep that moves the plan | ground station |
| `recall.py` | recall decision, who leaves next, gate hand-over; plus `leave_without_tower`, the drone's own recall when the tower is lost | ground station, and drone for `leave_without_tower` |
| `gcs_node.py` | the GCS process: runs `Tower`, writes the state, reports, deliveries and images. Started with `python -m swarm.gcs.gcs_node <folder>` | ground station |

## environment/

| Module | What it does | Where it runs |
|---|---|---|
| `radio.py` | `Radio`, the channel model: range test, airtime, bit errors, delay, kill and mute | simulator |
| `radio_node.py` | the radio process: every frame between the agents and the GCS passes through `Radio` here; writes the radio log. Started with `python -m swarm.environment.radio_node <folder>` | simulator |

## Two modules that serve both sides

`landing.py` and `recall.py` each hold functions for the drone and for the tower. They are kept whole, each in the folder of its larger half, so `drone/formation.py` and `drone/landing.py` import `gcs/recall.py`, and `gcs/tower.py` imports `drone/landing.py`. `common/teamlog.py` imports `comms/codec.py` to read frame types for the frame log. No module imports another one that imports it back.

## Running

`src/swarm_run.py` starts the radio process, the GCS process and one agent per drone.
