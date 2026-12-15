# Experimental Robotics Laboratory — Assignment 2: Autonomous Treasure Hunt

**ROS 2 Humble · Gazebo Harmonic · PlanSys2 · Nav2 · OpenCV ArUco**

> This completion pack is intended to be **merged into** the existing
> `~/Desktop/Unige/assignment2_ws/src/treasure_hunt_autonomy` package. It does
> not replace the packages provided by the professor.

## Objective and behaviour

The robot begins at `(0, -2)` knowing only `(target a)`. It discovers the clue
locations, key location and treasure location through the `/get_clue` oracle.
It must plan and execute the five PDDL actions and satisfy `(treasure_found)`.
The order of destinations is never given to the mission controller as a list.

In the default clues supplied for the course, the verified run was:

| Objective | Generated actions | Knowledge acquired |
| --- | --- | --- |
| Read A | `move_to start a`, `search_marker a`, `read_clue a` | `(clue_read a)`, `(target c)` |
| Read C | `move_to a c`, `search_marker c`, `read_clue c` | `(key_at b)`, `(treasure_at d)`, `(target b)`, `(target d)` |
| Acquire key | `move_to c b`, `search_marker b`, `pick_key b` | `(has_key rosbot)` |
| Claim treasure | `move_to b d`, `search_marker d`, `claim_treasure d` | `(treasure_found)` |

## Architecture

- **Gazebo / `erl1`** provides the robot, odometry, camera and simulated ArUco boxes.
- **ROS–Gazebo bridge** publishes `/scan` from the simulated laser.
- **Map server / Nav2** supply collision-aware navigation via `/navigate_to_pose`.
- **Testing localization** publishes a fixed `map → odom` transform for the known simulation spawn; the robot's EKF provides odometry. This is a fixed-spawn approximation, **not** SLAM or AMCL. Restart the world before a new mission.
- **PlanSys2 domain / problem experts + planner + executor** store facts and execute PDDL actions.
- **`move_to_executor`** uses Nav2 to navigate to a known map waypoint.
- **`search_marker_executor`** rotates the robot and detects ArUco markers from `/camera/image` using OpenCV. It publishes the actual observed ID to `/treasure_hunt/detected_marker_id` (`std_msgs/Int32`, transient-local QoS).
- **`read_clue_executor`** validates that the observed ID belongs to the expected location, calls `/get_clue` with that ID, and adds `target`, `key_at`, and `treasure_at` facts to the problem expert.
- **`key_treasure_executor`** supports `pick_key` and `claim_treasure`, validating the current location with the oracle before indicating action success.
- **`mission_controller`** inspects the current facts, selects the next objective, obtains a PlanSys2 plan and executes it, then replans after a newly read clue.

### Knowledge model

Initial instances: `rosbot:robot` and `start,a,b,c,d:location`.
Initial predicates: `(robot_at rosbot start)`, `(robot_free rosbot)`, `(target a)`.

On an oracle reply, `read_clue` translates upper-case locations to lower-case PDDL
identifiers:

- `clue_locations = ['C']` adds `(target c)`.
- `key_location = 'B'` adds `(key_at b)` and `(target b)`.
- `treasure_location = 'D'` adds `(treasure_at d)` and `(target d)`.

The PDDL domain from `treasure_hunt/pddl/treasure_domain.pddl` defines the
preconditions and effects for `move_to`, `search_marker`, `read_clue`, `pick_key`
and `claim_treasure`. No changes to the professor's domain are required.

### Mission selection and replanning

The current controller chooses an unread discovered target, acquires a key when
its location is known, and claims the treasure when it has the key and knows the
location. PlanSys2 determines navigation and marker-search actions needed to
satisfy each goal. After each finished plan, the controller inspects newly
learned facts and obtains another plan. The exact A → C → B → D example is **not**
stored as a fixed route in the controller.

## Build and run

Prerequisites: Ubuntu 22.04, ROS 2 Humble, Gazebo Harmonic, PlanSys2, Nav2,
OpenCV with ArUco, `cv_bridge`, `ros_gz_bridge`, and existing cloned `erl1`,
`treasure_hunt` and `treasure_hunt_interfaces` packages. The world models must
exist in `~/gazebo_models`. Do not source the separate Assignment 1 workspace.

```bash
source /opt/ros/humble/setup.bash
cd ~/Desktop/Unige/assignment2_ws
colcon build --symlink-install
source install/setup.bash
```

Stop all old Gazebo / Nav2 / PlanSys2 processes before starting a new run.
Ensure no old mission or duplicate lifecycle manager is running.

**Launch the entire simulated mission:**

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/Unige/assignment2_ws/install/setup.bash
ros2 launch treasure_hunt_autonomy assignment2_full.launch.py
```

The launcher starts the world, laser bridge, testing localization, map server,
Nav2, PlanSys2, oracle, five action performers and a readiness-gated mission
controller. Startup is guarded until main Nav2 servers, map server, transform,
oracle and performers are present and ready. First use of this *combined launcher*
needs an end-to-end verification on the local laptop; the individual components
were successfully tested beforehand.

### Verify success

The mission-controller terminal should eventually print:

```text
MISSION COMPLETE: treasure found!
```

Inspect PlanSys2 predicates with:

```bash
ros2 run plansys2_terminal plansys2_terminal
```

Then use `get problem predicates`. Look for `(has_key rosbot)` and
`(treasure_found)`.

## Testing a modified clue arrangement

The professor explicitly requires the solution to work with a different
`clues.yaml`. **This test is not yet demonstrated.** Do it in a *separate*
checkout or back up the original YAML; never modify the professor's upstream
GitHub. Inspect the YAML format and choose a logically consistent new arrangement:
A reveals a clue at a different location, that location reveals a key and a
separate treasure location, and the marker ID-to-location mapping remains the
fixed world mapping. Restart Gazebo, PlanSys2 and the oracle to reload the new
file. Run the entire mission and confirm `treasure_found` without editing the
controller. Restore the original YAML after the test.

Take special care that the oracle actually reads your modified YAML (a ROS
package installed file can differ from the source YAML). Check the oracle's
configuration resolution and use `colcon build --symlink-install` if required.
Record the alternative arrangement and its generated plans in this README.

## Validation and limitations

- Default-hunt run: **verified** from the user's live logs on December 15, 2026.
- One-command launch: **provided but needs a clean-run test**.
- Marker-to-oracle ID handoff: **patch provided but needs compilation and testing**.
- Modified clues: **needs a clean-run test**.
- `map → odom`: fixed transform suitable for this exact spawn, not real localization.
- Marker position/waypoint mapping is known from the course configuration; no
  clue destinations or treasure/key positions are hard-coded into the mission
  decision loop.
- Action cancellations and repeated clue knowledge updates should be hardened
  before deploying to a real robot. Nav2 goals must not be sent concurrently.

## Required submission material

- Your own GitHub repository with the assignment ROS packages / source. Do not
  push to the professor's GitHub.
- A comprehensive README: architecture, PDDL, knowledge updates, generated
  plans and startup instructions (this file is a starting point).
- A video linked from the README showing the **complete autonomous run**.
- Optional real ROSbot demonstration. The PDF does not require the real robot.

### Demonstration video

**TODO:** Record a clean run showing Gazebo movement, marker detections, the
mission-controller replanning log and the final `(treasure_found)` predicate.
Upload the video to your own repository or a video host, then insert the link:

`[Autonomous treasure hunt demonstration](YOUR_VIDEO_URL_HERE)`

### Assignment reference

Experimental Robotics Laboratory — *Assignment2_2026.pdf* (13 pages),
Carmine Tommaso Recchiuto.
