# Vehicle, camera and onboard computer

## Choice

| Part | Choice | Source of the numbers |
|---|---|---|
| Airframe | 3DR Iris class quadcopter (simulated `iris` airframe); real Iris+ 1,282 g with battery, 400 g payload, 16-22 min | 3DR Iris+ manual |
| Autopilot | ArduPilot on a Pixhawk-class flight controller, MAVLink 2, GPS | organisers' uavsim |
| Camera | Raspberry Pi Camera Module 3 Wide: Sony IMX708, 4608 x 2592, 1.4 um pixels, 2.75 mm lens, F2.2, 102 deg horizontal x 67 deg vertical field of view, 4 g | Raspberry Pi camera documentation |
| Camera mode | 2304 x 1296, processed at 10 frames per second (the sensor offers up to 56 frames per second in this mode) | Raspberry Pi camera documentation |
| Mount | fixed, looking straight down, top of the image toward the nose; no gimbal | team decision |
| Onboard computer | Raspberry Pi 5 (camera on a 22-pin to 15-pin cable), running the drone agent | Raspberry Pi documentation |
| Flight heights | search 20 m, gate relay drones also 20 m; return transit 45 m (search height + R_SAFE + 5 m); landing hold 6 m | `alt` 20 and `land_alt` 6 in `src/swarm/common/config.py`, transit in `src/swarm/common/geometry.py`; flown medians in `rs100_ship_s17` drone 10: arm 20.0 m, home 45.0 m, hold 6.0 m |

Why no gimbal: the agent only ever points the camera straight down, and the Iris+ manual gives 16 min with a gimbal against 22 min without it, below the 20 min battery rule. The agent corrects every detection for the drone's roll, pitch and heading at the moment the image was taken.

## How it is simulated

- Vehicle type `iris_cam3wide_fixed` (`assets/drone/registry/vehicles/`), payload `camera_imx708_wide_fixed`.
- Camera: Gazebo camera, 2304 x 1296, horizontal field of view 1.7802 rad (102 deg), 10 frames per second. Gazebo renders a distortion-free lens, so its vertical field of view is 69.6 deg instead of 67 deg, and there is no motion blur or rolling-shutter effect.
- Camera, mount and Raspberry Pi 5 are one rigid 0.10 kg block under the airframe (estimate; the Pi 5 weight is not published and must be weighed). The organisers' gimbal model weighs 0.23 kg, so the drone is lighter.
- The agent picks field of view and mount from the `CAMERAS` table in `src/swarm/drone/agent.py` by vehicle type; gimbal vehicles keep the level projection.

## Footprint

The shipped build searches at 20 m. 40 m was a tested variant and is kept here for comparison.

| | 20 m (shipped) | 40 m (tested variant) |
|---|---|---|
| Ground footprint | 49.4 m across x 26.5 m along the flight direction (27.8 m with the Gazebo lens) | 98.8 m across x 53 m along (55.6 m with the Gazebo lens) |
| Ground per pixel | 2.1 cm | 4.3 cm |
| Marker (2.4 m black square) | about 112 px | about 56 px |
| Reading sideways | up to 24.7 m, the half-width of the footprint | about 40 m (trees block steeper views) |

Markers decode reliably from about 23 px, so 20 m leaves about five times that margin. The lower height trades swath for detection margin and keeps the gate relay drones and the arm on one height layer.

## Evidence

Gazebo, organisers' 1 km world, one drone with this camera at 40 m height (the tested variant) and about 9 m/s, real drone agent code, three-frame confirmation. The sideways offset is the marker's distance from the drone's ground track, not its height:

| Heading | Marker | Sideways offset | Frames per second | Frames decoded | Confirmed | Position error |
|---|---|---|---|---|---|---|
| north-south | 6 | 0 m | 10.1 | 56 | yes | 1.33 m |
| north-south | 6 | 20 m | 9.9 | 56 | yes | 0.59 m |
| north-south | 6 | 40 m | 9.9 | 57 | yes | 0.69 m |
| north-south | 9 (next to trees) | 0 m | 10.0 | 58 | yes | 0.17 m |
| north-south | 9 | 20 m | 10.0 | 58 | yes | 0.74 m |
| north-south | 9 | 40 m | 10.0 | 57 | yes | 0.76 m |
| east-west | 6 | 0 m | 10.0 | 57 | yes | 0.19 m |
| east-west | 6 | 20 m | 10.0 | 59 | yes | 1.62 m |

There is no single-drone pass table at the shipped 20 m height. At 20 m the marker is twice as large in the image as in these passes. Gazebo flights of the shipped build at 20 m delivered 9 and 9 of 10 sites on time by the recall order (`fin100_s17`, `fin100_s23`, stopped there) and 7 of 10 in the full mission (`rs100_ship_s17`).

Earlier camera and height study. Fast simulator, 1 km field, 21 drones, ground-station radio 50 m (the radio setting before the organisers' 29 Nov answer), layouts 301-310, sites delivered on time out of 10:

| Camera | Drone range 100 | 75 | 50 |
|---|---|---|---|
| Stock 640 x 480 at 20 m | 8.6 | 7.4 | 4.8 |
| Camera Module 3 Wide at 40 m, 110 m lanes | 9.3 | 7.4 | 4.9 |
| Camera Module 3 Wide at 40 m, 80 m lanes | 8.9 | 7.4 | 5.1 |

## Not yet measured

- ArUco decoding speed on a real Raspberry Pi 5 at 2304 x 1296 (desktop, one core: 84 ms per frame).
- Real lens distortion, motion blur, rolling shutter and exposure in sun and canopy shade.
- Installed weight and loaded power of the Pi 5, camera, cable, regulator and mount, and the 20 min endurance case with reserve.
- Coverage robust to 15 deg roll. At 20 m a 15 deg roll moves the footprint 5.4 m sideways, which shrinks the strip each drone is sure to cover from 49.4 m to 38.6 m. The arm's `swath` setting (42 m, the slot gap above which the arm adds an offset pass) assumes near-level flight.
