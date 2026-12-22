# Planned Treasure Hunt

Experimental Robotics Laboratory, Assignment 2 (UniGe, 2026/27).

Four locations (A, B, C, D) each have an ArUco box. At the beginning the robot only knows that there
is a clue in A. Reading a marker (asking the oracle) reveals where other clues, the key and the
treasure are. The robot adds this to its knowledge base, plans with PlanSys2, drives with Nav2, and
replans when it learns something new, until it reaches the treasure with the key.

## Requirements

- Ubuntu 22.04 + ROS 2 Humble, or Ubuntu 24.04 + ROS 2 Jazzy
- Gazebo Harmonic, PlanSys2 4.0, Nav2
- The course packages [erl1](https://github.com/CarmineD8/erl1) (simulation) and
  [treasure_hunt_assignment2](https://github.com/CarmineD8/treasure_hunt_assignment2) (oracle,
  locations, PDDL domain)

```bash
# Humble (Gazebo Harmonic from packages.osrfoundation.org)
sudo apt install gz-harmonic ros-humble-ros-gzharmonic ros-humble-robot-localization ros-humble-xacro \
  ros-humble-cv-bridge ros-humble-image-transport-plugins ros-humble-rqt-image-view libopencv-dev \
  ros-humble-navigation2 ros-humble-plansys2-bringup ros-humble-plansys2-terminal
# Jazzy
sudo apt install ros-jazzy-ros-gz ros-jazzy-robot-localization ros-jazzy-xacro \
  ros-jazzy-cv-bridge ros-jazzy-image-transport-plugins ros-jazzy-rqt-image-view libopencv-dev \
  ros-jazzy-navigation2 ros-jazzy-plansys2-bringup ros-jazzy-plansys2-terminal
```

## Build

```bash
mkdir -p ~/exprob_ws/src && cd ~/exprob_ws/src
git clone https://github.com/Cb-dotcom/aruco_treasure_hunt_ExpRob1.git aruco_treasure_hunt
git clone https://github.com/CarmineD8/erl1.git
git clone https://github.com/CarmineD8/treasure_hunt_assignment2.git
mkdir -p ~/gazebo_models && cp -r erl1/models/. ~/gazebo_models/   # aruco_box_* models
cd ~/exprob_ws && colcon build --symlink-install && source install/setup.bash
```

## Run

One command starts the simulation, Nav2, the oracle, PlanSys2, the action executors and the mission:
```bash
ros2 launch treasure_hunt_autonomy_bringup treasure_hunt.launch.py
```
The `mission_controller` log shows every plan and ends with `[DONE] treasure found!`.

| Launch argument | Default | Meaning |
|---|---|---|
| `clues_file` | `clues.yaml` of the course | the hunt, read only by the oracle |
| `locations_file` | `locations.yaml` of the course | coordinates of the locations |
| `domain_file` | `treasure_domain.pddl` of the course | PDDL domain |
| `rviz` | `true` | open RViz |

A different hunt (key in D, treasure in B), with the same code:
```bash
ros2 launch treasure_hunt_autonomy_bringup treasure_hunt.launch.py \
  clues_file:=$(ros2 pkg prefix --share treasure_hunt_autonomy_bringup)/config/clues_alternative.yaml
```

Optional views, in other terminals:
```bash
ros2 run rqt_image_view rqt_image_view /aruco/debug_image   # camera with the markers drawn
ros2 run plansys2_terminal plansys2_terminal                # then: get problem predicates
```

## Architecture

- `treasure_hunt_autonomy`: the mission controller and the five action executors (C++)
- `treasure_hunt_autonomy_bringup`: launch files, parameters and map
- `aruco_hunt` (assignment 1): the ArUco detector, reused as it is

```mermaid
flowchart LR
  mc[mission_controller] -- "goal, plan" --> ps[PlanSys2]
  ps -- "actions" --> mv[move_to] & se[search_marker] & rc[read_clue] & pk["pick_key, claim_treasure"]
  mv -- "/navigate_to_pose" --> nav[Nav2 + AMCL]
  nav --> cmd["/cmd_vel"]
  se --> cmd
  cam["/camera/image"] --> det[aruco_detector]
  det -- "/aruco/detections" --> se
  se -- "/detected_marker" --> rc & pk
  rc & pk -- "/get_clue" --> or[oracle]
  rc -- "new facts" --> ps
```

| Node | Role |
|---|---|
| `mission_controller` | Sets the initial knowledge, then runs the mission loop below |
| `move_to` | Sends the waypoint of the destination to Nav2. Cancels it if the plan is cancelled |
| `search_marker` | Rotates in place until the marker of the location is detected, stores its id on `/detected_marker` |
| `read_clue` | Asks the oracle with the detected id, adds the new facts to the problem |
| `pick_key`, `claim_treasure` | Ask the oracle to confirm that the key or the treasure is really there |
| `aruco_detector` | Detects the markers in the camera image |

The five actions run in one process, `action_executors`, one node per PDDL action. The three actions
that use the oracle share one base class, which also checks that the oracle places the detected
marker in the location the robot is supposed to be in.

### Mission loop (`mission_controller`)

```mermaid
stateDiagram-v2
  [*] --> PLAN
  PLAN --> TREASURE: plan for (treasure_found) exists
  PLAN --> EXPLORE: no plan, unread clues
  PLAN --> FAILED: no plan, no unread clue
  EXPLORE --> PLAN: clues read, new facts added
  EXPLORE --> FAILED: an action failed
  TREASURE --> DONE: treasure claimed
  TREASURE --> FAILED: an action failed
  DONE --> [*]
```

The goal is always `(treasure_found)`. When it cannot be planned, the robot does not know enough, so
the goal becomes `(and (clue_read l) ...)` for every `l` with `(target l)` and not `(clue_read l)`.
The order of the locations is never written in our code: getting the key before the treasure comes
from the preconditions of `claim_treasure`.

### PDDL domain

The reference domain of the course is used without changes.

| Action | Duration | Main conditions | Effects |
|---|---|---|---|
| `move_to ?r ?from ?to` | 10 | `robot_at from` | `robot_at to`, no marker in view |
| `search_marker ?r ?l` | 5 | `robot_at l`, `target l` | `marker_in_view r l` |
| `read_clue ?r ?l` | 1 | `robot_at l`, `marker_in_view r l` | `clue_read l` |
| `pick_key ?r ?l` | 1 | `robot_at l`, `marker_in_view r l`, `key_at l` | `has_key r`, not `key_at l` |
| `claim_treasure ?r ?l` | 1 | `robot_at l`, `marker_in_view r l`, `treasure_at l`, `has_key r` | `treasure_found` |

Every action also needs `robot_free`, so the robot does one thing at a time.

### Knowledge base

Initial facts, set by `mission_controller`: `(robot_at rosbot start) (robot_free rosbot) (target a)`.
The location objects are the names in `locations.yaml`.

The effects of the actions are applied by PlanSys2. What the clue says cannot be in the domain, so
`read_clue` adds it to the problem expert while it runs:

| Oracle answer | New facts |
|---|---|
| `clue_locations` contains `C` | `(target c)` |
| `key_location = B` | `(key_at b) (target b)` |
| `treasure_location = D` | `(treasure_at d) (target d)` |
| `key_here` / `treasure_here` | `(key_at l)` / `(treasure_at l)`, for hunts where no earlier clue said it |

### Example: the plans of the default hunt

From the log of a run:
```
[PLANNING] (and (treasure_found)): no plan
[PLANNING] (and (clue_read a)):
    0.000: (move_to rosbot start a) [10]
   10.001: (search_marker rosbot a) [5]
   15.002: (read_clue rosbot a) [1]
Clue at a: There is a clue in C.
  new fact: (target c)
[PLANNING] (and (treasure_found)): no plan
[PLANNING] (and (clue_read c)):
    0.000: (move_to rosbot a c) [10]
   10.001: (search_marker rosbot c) [5]
   15.002: (read_clue rosbot c) [1]
Clue at c: The treasure is in D, but you need the key: it is in B.
  new fact: (key_at b)
  new fact: (target b)
  new fact: (treasure_at d)
  new fact: (target d)
[PLANNING] (and (treasure_found)):
    0.000: (move_to rosbot c b) [10]
   10.001: (search_marker rosbot b) [5]
   15.002: (pick_key rosbot b) [1]
   16.003: (move_to rosbot b d) [10]
   26.004: (search_marker rosbot d) [5]
   31.005: (claim_treasure rosbot d) [1]
[DONE] treasure found!
```
With `clues_alternative.yaml` the last plan goes to D for the key and then to B for the treasure.
PlanSys2 also prints `Plan not found` as an error: it is expected while the clues are not enough.

### Navigation

- **Map:** generated from the walls and boxes of the Gazebo world by `generate_map.py`.
- **Localization:** AMCL on `/scan`, starting from the spawn pose (0, −2).
- **Nav2:** only the servers that are needed (planner, controller, recoveries, BT navigator). The
  final heading is free, because `search_marker` rotates anyway.

## Changing things

No parameter below needs a rebuild (with `--symlink-install`).

| To change | Edit |
|---|---|
| Rotation speed or time limit of the search | `search_marker` in `config/sim.yaml` |
| Topics, oracle service, timeouts | `config/sim.yaml` |
| Driving speed, tolerances, distance from walls | `config/nav2_params.yaml` |
| The hunt | a new clues file, `clues_file:=` |
| Coordinates, or a new location | a new locations file, `locations_file:=`, plus its marker in `search_marker.marker_ids` |
| First known clue, start location | `mission_controller` in `config/sim.yaml` |
| PDDL conditions, durations | a copy of the domain, `domain_file:=` |
| A new action | the domain, a class in `treasure_hunt_autonomy`, one line in `action_executors.cpp` |

## Videos

- Default hunt: *link*
- Different clues: *link*
