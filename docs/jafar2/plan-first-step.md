# Plan: first step on the rover (turret tracker)

Status: draft for discussion between Anders and Fehmi. Process: `AGENTS.md`.
Rover facts come from Fehmi's README (branch `add-rover-readme`) and are not repeated here.

## Goal

The pan-tilt camera follows a person, and the LED brightens on lock. The wheels never move
in this step. Along the way we get the pieces later projects need (follow-me, mapping,
the RESCUE mobile node): a safe turret driver, person detection, and a tracking loop
we can test in simulation.

Already in place, so not part of this plan: the survey (README), ROS 2 Jazzy with the
`ugv_*` packages, the Gazebo simulation with a mock ESP32, and the browser view
`~/rover_view.py` with camera, depth and the LiDAR scan.

## Who does what

- **Fehmi** has the robot and runs everything on the hardware, and gives the go/no-go
  before any command that moves the turret.
- **Anders** writes code, reviews, and approves Fehmi's changes; sees hardware results
  as logs, screenshots and short videos.
- **Agents** follow the card: Claude Code leads; Gemini and Claude Code review each other.

## Milestones

Each item is one small pull request.

0. **Hardware run rule on the card.** Add to `AGENTS.md`: commands that move the robot
   (wheels, pan-tilt, LED) run only with Fehmi present, after the simulation test for that
   code has passed; agents ask before sending them. The README's safety notes stay as
   the detailed how-to.
1. **Where code lives.** Today the ROS 2 workspace and `rover_view.py` live only on the
   rover. Decide whether they move into this repository (proposal: yes, as the
   workspace's `src/` plus a `tools/` folder), so new code is reviewed like the rest.
2. **How pan-tilt and LED reach the ESP32.** Read `ugv_driver`'s protocol module and the
   legacy `~/ugv_jetson/base_ctrl.py` to find the gimbal and LED commands and their units
   and limits. Code reading only, no commands sent. Write it up in `docs/turret.md`.
3. **Turret driver.** Add pan-tilt and LED to the driver (or a small `ugv_turret` node):
   a ROS 2 command topic in degrees, hard limits on angle, speed and LED brightness,
   a stop that centres the turret and turns the LED off, and the state published back.
   Teach `mock_esp32_node` the same commands. Unit tests and a simulation test first;
   then Fehmi's first hardware run, a slow sweep across the full range.
4. **Person detection.** A node that finds people in the turret camera image
   (`/dev/video0`) and publishes boxes. Pick a small model that fits the Orin Nano 4 GB
   on JetPack 6; tune it on recorded video before running live.
5. **Tracking loop.** Keep the person centred with a proportional controller and a dead
   band; LED brightens on lock and dims on loss; centre after a few seconds without a
   target. Tested in simulation with recorded video before hardware.
6. **Live view.** Draw the detection box and lock state on the camera feed in
   `rover_view.py`.

**Done when:** in a 2-minute test filmed by Fehmi the turret follows one person walking
around the rover, never hits its angle limits, and the stop works at once.

## Open questions

- Can Anders reach the rover's view from his side (shared network or VPN), or do we
  rely on recordings? Matters most from milestone 3.
- Turret camera only, or use the OAK-D Lite's depth to help find people? Start with the
  turret camera, since it moves with the turret and closes the loop.
- Where do recordings live? Not in the repository.
