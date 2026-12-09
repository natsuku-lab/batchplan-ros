# Configuring the planner node

How `batchplan_planner` divides a workcell URDF between robot and world collision geometry, which search settings it exposes, and how it executes and cancels trajectories.

- [Workcells](#workcells)
- [Collision visualization](#collision-visualization)
- [Joint limits](#joint-limits)
- [Search settings](#search-settings)
- [Execution and cancellation](#execution-and-cancellation)

## Workcells

A workcell URDF can hold both a moving robot and fixed equipment such as tables and fixtures. By default the whole URDF is the robot: every link shares the collision-sphere fit, and large fixed objects take spheres from the arm. Set `robot_link_roots` to keep the fixed equipment out of the fit and plan around it as world geometry:

```bash
ros2 launch batchplan_ros planner.launch.py 'robot_link_roots:=[ur/base_link]'
```

Only the **strict descendants** of these links are the robot; the named roots themselves are not, unless they descend from another root. Several roots select the union of their descendants. Every other link must be fixed to the URDF's root, and each IK frame must be a robot link; otherwise the node refuses the description at startup.

All links, joints and frames are kept. Only collision ownership changes:

- **Robot links** are checked as fitted spheres, and each trajectory once more against their meshes.
- **Other links** become world obstacles in their link's frame: boxes, spheres, cylinders, and `<capsule radius="..." length="..."/>`, where `length` is the distance between the caps' centers. A mesh becomes a distance grid, so it must be a closed surface.

These obstacles are part of every request, alongside the request's planning scene, including IK and Cartesian-path requests that carry no scene. A scene object cannot take a world link's name. A robot link may touch a world obstacle it touches in every configuration, as the first moving link rests on a base that is part of the world (batchplan finds these at startup by sampling); SRDF `disable_collisions` pairs that name a world link apply too, and a request's allowed collision matrix overrides both. MoveIt's planning scene carries a matrix that names every link, so through MoveIt the SRDF's pairs decide, as they do for MoveIt's own checks.

| Parameter | Default | Meaning |
|---|---|---|
| `robot_link_roots` | `[]` | Links whose strict descendants are the robot; empty for the whole URDF. |
| `sphere_budget` | unset | Collision spheres for the robot links. Unset, batchplan derives it from the robot: six for each moving link with collision geometry and at least 64 for each hand, so a single arm gets at least 64 and TIAGo Pro's two arms more. Coarse spheres reach past the geometry and can refuse goals MoveIt accepts. The node refits models cached by 0.18 so the saved self-collision pairs reflect the 0.19 proof over the joint limits. Changing the budget, position limits or contents of a robot collision mesh also starts a new fit. |
| `world_sdf_voxel_size` | `0.01` | Grid spacing of a world mesh's distance grid, in meters. |

batchplan decides which values, shapes and meshes it can plan with, and the node reports its refusal at startup.

Sphere cache keys include the contents of the collision meshes used by the fit
and any position limits that override the URDF. Editing a collision mesh in
place triggers a refit. Changing a position limit recomputes the ignored
self-collision pairs. The cached model's `source` records the fit's inflation and
budget scale. In unbounded mode, malformed, open, or inconsistently oriented
meshes can make the actual sphere overhang exceed what those figures suggest.

### Bounded collision spheres

To cap sphere overhang, pass a parameter file at startup.

```yaml
# bounded-spheres.yaml
/**:
  ros__parameters:
    sphere_budget: 2048
    sphere_max_overhang: 0.002
```

```bash
ros2 launch batchplan_ros planner.launch.py parameters_file:=/absolute/path/bounded-spheres.yaml
```

`sphere_max_overhang` is a read-only ROS `double` in meters. Its default of
`-1.0` disables the limit; `0.0` keeps spheres within the closed mesh, and
`0.002` permits at most 2 mm of overhang. The node maps `-1.0` to
`SphereOptions::max_overhang: None` and nonnegative values to `Some(value)`.
`PlannerOptions::sphere_max_overhang` uses the same optional representation.

Bounded fitting caps each final radius at its clearance to the original
triangle surface plus the requested limit, rounding inward. The sphere budget
and the overhang limit both hold even where clipping leaves mesh surfaces
uncovered. Check the `qualify` report's surface gap. Final mesh path
validation remains enabled.

Bounded mode rejects open, inconsistently wound, or nonfinite meshes and links
where no sphere fits. The core revalidates the overhang of supplied
and cached models against the geometry. ROS scene attachments inherit the
overhang limit. Their sphere budget guides the choice of fitting method.
Direct core attachments and per-problem held objects use their own sphere options.

## Collision visualization

`~/collision_spheres` publishes the collision model as a `visualization_msgs/msg/MarkerArray` with transient-local QoS: add an RViz MarkerArray display with matching durability. Robot spheres are cyan and world obstacles orange, each in its link's frame and frame-locked, so they follow TF. A world mesh is drawn as its triangles. The markers show the URDF's model, not the objects of individual planning scenes.

## Joint limits

Set `joint_limits_file` to a MoveIt-style YAML file with a top-level `joint_limits`
map, or pass the same fields as ROS startup parameters. Pass a ROS parameter file
to `planner.launch.py` with `parameters_file:=...`.

```yaml
/**:
  ros__parameters:
    joint_limits:
      panda_joint1:
        has_velocity_limits: true
        max_velocity: 2.0
        has_acceleration_limits: true
        max_acceleration: 3.75
```

On the command line, use dotted names such as
`-p joint_limits.panda_joint1.has_velocity_limits:=true` and
`-p joint_limits.panda_joint1.max_velocity:=2.0`. ROS parameters override
individual values from the limits file. Enabled limits require finite values.
Position bounds must be ordered, and velocity, acceleration, and jerk limits
must be positive. The planner warns and skips entries for joints absent from
the robot. Use the expanded names for planar joints (`_x`, `_y`, `_theta`) and
floating joints (`_x`, `_y`, `_z`, `_rx`, `_ry`, `_rz`).

## Search settings

The node exposes the following search settings.

| Prefix | Settings |
|---|---|
| `ik.*` | `seeds`, `iterations`, `max_step`, `position_tolerance`, `rotation_tolerance`, `rng_seed` |
| `planning.*` | `seeds`, `control_points`, `max_samples`, `clearance`, `rng_seed` |
| `cartesian.*` | `step`, `precision`, `rotation_precision` |
| the node's own | `solutions_per_pose` (4 IK solutions planned to per pose goal), `solution_distance` (0.05, how far apart in joint space they must be), `default_planning_time` (5 s, for requests that allow none), `trajectory_dt` (0.02 s reference time between waypoints and mesh checks at full speed), `trajectory_ds` (0.0 maximum per-joint displacement between waypoints and mesh checks) |

Either spacing limit can be disabled with `0.0`. When both are positive, a waypoint is added when either limit is reached. Both cannot be zero.

When upgrading from 0.18, move `planning.rrt.max_iterations` to `planning.max_samples`. Set `planning.clearance` to the desired shortcut clearance in meters (default 0.01). The initial search requests 1.5 times that distance. The unified `planning.rng_seed` defaults to 0 for search and optimization. In 0.18 it defaulted to 2 and controlled optimization alone. Remove unlisted settings from parameter files and service clients.

Defaults are batchplan's; see its [planning guide](https://github.com/natsuku-lab/batchplan/blob/main/docs/planning.md) for what each option does. A pose goal's tolerances can tighten `ik.position_tolerance` and `ik.rotation_tolerance`, and a Cartesian request's positive `max_step` replaces `cartesian.step`.

The node checks its own four settings and asks batchplan about the rest, at startup and at every update, so a value batchplan refuses is refused with batchplan's message.

### At startup

The node silently ignores retired YAML keys. For example, `planning.rrt.max_iterations: 20000` leaves `planning.max_samples` at its default of 10000.

Each setting is a read-only ROS parameter of the same name (`ros2 param get /batchplan_planner ik.seeds`). Set them in a parameter file:

```yaml
# search.yaml
/**:
  ros__parameters:
    ik.seeds: 128
    solutions_per_pose: 8
    planning.max_samples: 20000
```

```bash
ros2 launch batchplan_ros planner.launch.py parameters_file:=/absolute/path/search.yaml
```

### While running

`~/get_planner_params` and `~/set_planner_params` (`moveit_msgs/srv/GetPlannerParams`, `SetPlannerParams`) read and change the settings of a group and planner (`batchplan`, or `LIN` for straight-line moves; an empty planner name means `batchplan`). An update without a group applies to every group that has no settings of its own. An unknown key, including a retired one, causes the node to reject the whole update and log the unknown key. An invalid value also rejects the whole update. The service returns no status. Read the settings back or check the node log. A request plans with the settings its group has when it starts. Settings last until the node stops.

Through MoveIt the same settings are move_group's `/get_planner_params` and `/set_planner_params`, and **Planner Parameters** in RViz once the `batchplan` planner is selected under **Context → Planning Library**. The plugin sends each change to the node as it is made and shows what the node then holds. An update without a group is added to every group's settings; `replace` applies to a group's update only. If the node is not running when move_group loads the plugin (it waits 60 s), MoveIt shows no parameters and plans use the node's own settings.

### Planning time and attempts

A request's `allowed_planning_time` is shared by its `num_planning_attempts`. An attempt that finds no IK solution or no path is followed by another with different IK, optimization and RRT seeds, until one succeeds or the time is up. A `LIN` request follows one straight line, so it is attempted once.

## Execution and cancellation

A goal that is not plan-only is executed through the `controller_action` `FollowJointTrajectory` server. The node bounds every wait on the controller:

| Parameter | Default | The controller's time |
|---|---|---|
| `controller_response_timeout` | `5.0` s | For its action server to appear, to answer a goal request, to answer a cancel request, and to report the end of a cancelled goal. |
| `controller_result_margin` | `30.0` s | For a trajectory's result, past the trajectory's own duration. |

Cancelling `~/move_group` or `~/sequence_move_group`:

- **While planning:** the plan is dropped and no trajectory is sent.
- **While executing:** the node cancels the controller's goal, including one the controller has not yet accepted, and waits for the controller to report its end. The result is `PREEMPTED` once it has.
- **A stop that cannot be confirmed** is `CONTROL_FAILED`, never `PREEMPTED`: the controller refused or did not answer the cancel, or did not report the goal's end in time.

Without a cancel, a controller that does not appear, does not answer the goal request, or gives no result in time fails the goal with `CONTROL_FAILED`. The node then cancels the controller's goal, and the message says whether the controller confirmed that it stopped. A goal the controller accepts only after the node has given up is cancelled too, and the outcome goes to the node's log.

Through MoveIt, a planning context cancels only its own request.
