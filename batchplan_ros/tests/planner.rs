//! The planner through its interface: MoveIt requests and scenes in, trajectories and error codes
//! out, on MoveIt's own Panda description. Run inside the pixi environment, which provides it.

use std::fmt::Write as _;
use std::path::PathBuf;
use std::sync::LazyLock;

use batchplan::glam::{Quat, Vec3};
use batchplan::{Hand, MeshModel, Obstacle, Pose, Shape, World, WorldId};
use batchplan_ros::{Answer, Planner, PlannerOptions};
use ros_env::geometry_msgs::msg as geometry;
use ros_env::moveit_msgs::msg::{
    AllowedCollisionEntry, AllowedCollisionMatrix, AttachedCollisionObject, CollisionObject,
    Constraints, JointConstraint, MotionPlanRequest, MotionSequenceItem, MotionSequenceRequest,
    MotionSequenceResponse, MoveItErrorCodes as Code, OrientationConstraint, PlanningScene,
    PositionConstraint, PositionIKRequest, RobotTrajectory,
};
use ros_env::moveit_msgs::srv::GetCartesianPath_Request;
use ros_env::sensor_msgs::msg::JointState;
use ros_env::shape_msgs::msg::{Mesh, MeshTriangle, SolidPrimitive};

const ARM: [&str; 7] = [
    "panda_joint1",
    "panda_joint2",
    "panda_joint3",
    "panda_joint4",
    "panda_joint5",
    "panda_joint6",
    "panda_joint7",
];
const READY: [f64; 7] = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785];

const SRDF: &str = r#"<robot name="panda">
  <group name="panda_arm"><chain base_link="panda_link0" tip_link="panda_link8"/></group>
  <group name="hand"><link name="panda_hand"/><link name="panda_leftfinger"/><link name="panda_rightfinger"/></group>
  <group name="panda_arm_hand"><group name="panda_arm"/><group name="hand"/></group>
  <end_effector name="hand" parent_link="panda_link8" group="hand" parent_group="panda_arm"/>
  <virtual_joint name="virtual_joint" type="fixed" parent_frame="world" child_link="panda_link0"/>
  <disable_collisions link1="panda_hand" link2="panda_leftfinger" reason="Adjacent"/>
</robot>"#;

fn share() -> PathBuf {
    let prefix = std::env::var("CONDA_PREFIX").expect("run inside the pixi environment");
    PathBuf::from(prefix).join("share")
}

fn panda_urdf() -> String {
    std::fs::read_to_string(share().join("moveit_resources_panda_description/urdf/panda.urdf"))
        .unwrap()
}

fn options() -> PlannerOptions {
    PlannerOptions {
        package_dirs: vec![share()],
        cache_dir: Some(std::env::temp_dir().join("batchplan-ros-tests")),
        ..Default::default()
    }
}

fn panda(srdf: &str) -> Planner {
    Planner::try_new(&panda_urdf(), Some(srdf), &options()).unwrap()
}

#[test]
fn widening_joint_limits_refits_cached_collision_pairs() {
    let urdf = r#"<robot name="slide">
      <link name="base"/>
      <link name="wall"><collision><geometry><sphere radius="0.02"/></geometry></collision></link>
      <link name="tip"><collision><geometry><sphere radius="0.02"/></geometry></collision></link>
      <joint name="fixture" type="fixed"><parent link="base"/><child link="wall"/>
        <origin xyz="0.2 0 0"/></joint>
      <joint name="slide" type="prismatic"><parent link="base"/><child link="tip"/>
        <axis xyz="1 0 0"/><limit lower="0" upper="0.2" velocity="1" effort="1"/></joint>
    </robot>"#;
    let dir = std::env::temp_dir().join(format!("batchplan-ros-slide-{}", std::process::id()));
    let mut options = PlannerOptions {
        ee_links: vec!["tip".into()],
        cache_dir: Some(dir.clone()),
        ..Default::default()
    };
    options.joint_limits.insert(
        "slide".into(),
        batchplan::JointLimits {
            position: Some([0.0, 0.05]),
            ..Default::default()
        },
    );
    let ignores_pair = |options: &PlannerOptions| {
        let planner = Planner::try_new(urdf, None, options).unwrap();
        planner.robot().collision_model().ignores("wall", "tip")
    };
    assert!(ignores_pair(&options));
    options.joint_limits.clear();
    let reaches_wall = !ignores_pair(&options);
    std::fs::remove_dir_all(dir).unwrap();
    assert!(reaches_wall, "the wider stroke can reach the wall");
}

#[test]
fn replacing_a_collision_mesh_refits_the_robot() {
    let dir = std::env::temp_dir().join(format!("batchplan-ros-mesh-cache-{}", std::process::id()));
    let package = dir.join("fixture");
    std::fs::create_dir_all(&package).unwrap();
    std::fs::write(
        package.join("package.xml"),
        "<package><name>fixture</name></package>",
    )
    .unwrap();
    let mesh = package.join("tip.obj");
    let urdf = r#"<robot name="slide"><link name="base"/><link name="tip">
      <collision><geometry><mesh filename="package://fixture/tip.obj"/></geometry></collision></link>
      <joint name="slide" type="prismatic"><parent link="base"/><child link="tip"/>
        <axis xyz="1 0 0"/><limit lower="0" upper="1" velocity="1" effort="1"/></joint></robot>"#;
    let mut options = PlannerOptions {
        ee_links: vec!["tip".into()],
        package_dirs: vec![package],
        cache_dir: Some(dir.join("cache")),
        ..Default::default()
    };
    let write_mesh = |x: u8| {
        let tetrahedron = format!(
            "v {x} 0 0\nv {x}.1 0 0\nv {x} 0.1 0\nv {x} 0 0.1\nf 1 3 2\nf 1 2 4\nf 2 3 4\nf 3 1 4\n"
        );
        std::fs::write(&mesh, tetrahedron).unwrap();
    };
    let fit = |options: &PlannerOptions| {
        let planner = Planner::try_new(urdf, None, options).unwrap();
        planner.robot().collision_model().spheres["tip"].clone()
    };
    write_mesh(0);
    let original = fit(&options);
    let overlay = dir.join("overlay");
    let overlay_package = overlay.join("fixture");
    std::fs::create_dir_all(&overlay_package).unwrap();
    std::fs::copy(
        dir.join("fixture/package.xml"),
        overlay_package.join("package.xml"),
    )
    .unwrap();
    std::fs::copy(&mesh, overlay_package.join("tip.obj")).unwrap();

    write_mesh(1);
    let replaced = fit(&options);
    options.package_dirs.insert(0, overlay);
    let overlaid = fit(&options);
    std::fs::remove_dir_all(dir).unwrap();
    assert_eq!(
        overlaid, original,
        "the first overlay supplies the original mesh"
    );
    assert!(!original.is_empty() && original.iter().all(|s| s[0] < 0.2));
    assert!(
        !replaced.is_empty() && replaced.iter().all(|s| s[0] > 0.9),
        "the fitted spheres must follow the replacement mesh"
    );
}

/// The wall of `obstacles_in_the_scene_are_avoided`: in front of the robot, between two reaches.
const WALL: ([f64; 3], [f64; 3]) = ([0.55, 0.0, 0.3], [0.1, 0.3, 0.6]);

/// The Panda in a workcell URDF, mounted off the cell's origin and turned, beside the wall. Its
/// base link, a floor of two boxes and the wall are fixed links outside `robot_link_roots`, so
/// world obstacles; the first moving link rests on the base's mesh. The wall hangs from `mount`,
/// which is where the base is, so it stands in the base's frame where `WALL` says.
static CELL: LazyLock<Planner> = LazyLock::new(|| {
    let ([x, y, z], [dx, dy, dz]) = WALL;
    let at = r#"<origin xyz="0.2 -0.1 0" rpy="0 0 0.5"/>"#;
    let fixtures = format!(
        r#"<link name="cell"/>
        <link name="floor">
          <collision><origin xyz="0 0 -0.6"/><geometry><box size="2 2 0.1"/></geometry></collision>
          <collision><origin xyz="0 -1.5 0"/><geometry><box size="0.1 0.1 0.1"/></geometry></collision>
        </link>
        <link name="mount"/>
        <link name="wall"><collision><geometry><box size="{dx} {dy} {dz}"/></geometry></collision></link>
        <joint name="cell_floor" type="fixed"><parent link="cell"/><child link="floor"/></joint>
        <joint name="cell_arm" type="fixed"><parent link="cell"/><child link="panda_link0"/>{at}</joint>
        <joint name="cell_mount" type="fixed"><parent link="cell"/><child link="mount"/>{at}</joint>
        <joint name="mount_wall" type="fixed"><parent link="mount"/><child link="wall"/>
          <origin xyz="{x} {y} {z}"/></joint>
        <link name="panda_link0">"#
    );
    // Ahead of the robot's links, so that the base is not the first world obstacle.
    let urdf = panda_urdf().replacen(r#"<link name="panda_link0">"#, &fixtures, 1);
    let srdf = SRDF.replace(r#"child_link="panda_link0""#, r#"child_link="cell""#);
    let options = PlannerOptions {
        robot_link_roots: vec!["panda_link0".into()],
        ..options()
    };
    Planner::try_new(&urdf, Some(&srdf), &options).unwrap()
});

static PLANNER: LazyLock<Planner> = LazyLock::new(|| panda(SRDF));
/// As MoveIt's Panda configuration has it: the root on a floating virtual joint from `world`.
static FLOATING: LazyLock<Planner> =
    LazyLock::new(|| panda(&SRDF.replace(r#"type="fixed""#, r#"type="floating""#)));

fn state(names: &[&str], positions: &[f64]) -> JointState {
    JointState {
        name: names.iter().map(|n| n.to_string()).collect(),
        position: positions.to_vec(),
        ..Default::default()
    }
}

/// The arm at `arm`, the fingers half open.
fn current(arm: &[f64]) -> JointState {
    let mut names = ARM.to_vec();
    names.extend(["panda_finger_joint1", "panda_finger_joint2"]);
    state(&names, &[arm, &[0.02, 0.02]].concat())
}

fn joint_goal(names: &[&str], values: &[f64]) -> Constraints {
    let joint_constraints = names
        .iter()
        .zip(values)
        .map(|(n, &v)| JointConstraint {
            joint_name: n.to_string(),
            position: v,
            tolerance_above: 1e-3,
            tolerance_below: 1e-3,
            weight: 1.0,
        })
        .collect();
    Constraints {
        joint_constraints,
        ..Default::default()
    }
}

fn pose_msg(p: Pose) -> geometry::Pose {
    let [x, y, z, w] = p.rotation.to_array().map(f64::from);
    geometry::Pose {
        position: geometry::Point {
            x: p.position.x.into(),
            y: p.position.y.into(),
            z: p.position.z.into(),
        },
        orientation: geometry::Quaternion { x, y, z, w },
    }
}

fn pose_goal(link: &str, frame: &str, target: Pose) -> Constraints {
    let mut position = PositionConstraint {
        link_name: link.into(),
        weight: 1.0,
        ..Default::default()
    };
    position.header.frame_id = frame.into();
    let sphere = SolidPrimitive {
        type_: SolidPrimitive::SPHERE,
        dimensions: [1e-3].as_slice().try_into().unwrap(),
        ..Default::default()
    };
    position.constraint_region.primitives.push(sphere);
    position
        .constraint_region
        .primitive_poses
        .push(pose_msg(Pose {
            position: target.position,
            rotation: Quat::IDENTITY,
        }));
    let mut orientation = OrientationConstraint {
        link_name: link.into(),
        orientation: pose_msg(target).orientation,
        absolute_x_axis_tolerance: 1e-2,
        absolute_y_axis_tolerance: 1e-2,
        absolute_z_axis_tolerance: 1e-2,
        weight: 1.0,
        ..Default::default()
    };
    orientation.header.frame_id = frame.into();
    Constraints {
        position_constraints: vec![position],
        orientation_constraints: vec![orientation],
        ..Default::default()
    }
}

fn request(group: &str, goals: Vec<Constraints>) -> MotionPlanRequest {
    MotionPlanRequest {
        group_name: group.into(),
        goal_constraints: goals,
        ..Default::default()
    }
}

fn cuboid(id: &str, frame: &str, center: [f64; 3], size: [f64; 3]) -> CollisionObject {
    let mut object = CollisionObject {
        id: id.into(),
        operation: CollisionObject::ADD,
        ..Default::default()
    };
    object.header.frame_id = frame.into();
    object.primitives.push(SolidPrimitive {
        type_: SolidPrimitive::BOX,
        dimensions: size.as_slice().try_into().unwrap(),
        ..Default::default()
    });
    let mut at = geometry::Pose::default();
    (at.position.x, at.position.y, at.position.z) = (center[0], center[1], center[2]);
    object.primitive_poses.push(at);
    object
}

fn scene(objects: Vec<CollisionObject>) -> PlanningScene {
    let mut scene = PlanningScene {
        is_diff: true,
        ..Default::default()
    };
    scene.world.collision_objects = objects;
    scene
}

fn plan(request: &MotionPlanRequest, scene: &PlanningScene, start: &[f64]) -> Answer {
    PLANNER.plan(request, scene, Some(&current(start)))
}

fn succeeded(answer: &Answer) {
    assert_eq!(
        answer.error_code.val,
        Code::SUCCESS,
        "{}",
        answer.error_code.message
    );
}

fn path_length(answer: &Answer) -> f64 {
    answer
        .trajectory
        .joint_trajectory
        .points
        .windows(2)
        .map(|w| {
            w[0].positions
                .iter()
                .zip(&w[1].positions)
                .map(|(x, y)| (x - y).powi(2))
                .sum::<f64>()
                .sqrt()
        })
        .sum::<f64>()
}

/// The planned joints at waypoint `k`, with the joints the trajectory leaves out at `rest`.
fn waypoint(answer: &Answer, k: usize, rest: &[f32]) -> Vec<f32> {
    joints_at(&answer.trajectory, k, rest)
}

fn joints_at(trajectory: &RobotTrajectory, k: usize, rest: &[f32]) -> Vec<f32> {
    let names = PLANNER.robot().joint_names();
    let t = &trajectory.joint_trajectory;
    let mut q = rest.to_vec();
    for (name, v) in t.joint_names.iter().zip(&t.points[k].positions) {
        q[names.iter().position(|n| n == name).unwrap()] = *v as f32;
    }
    q
}

/// Where the hand's IK frame (panda_link8) is at each waypoint, and when, from a start at `arm`.
fn hand_path(trajectory: &RobotTrajectory, arm: &[f64]) -> Vec<(f64, Vec3)> {
    let rest = full(arm);
    let points = &trajectory.joint_trajectory.points;
    (0..points.len())
        .map(|k| {
            let q = joints_at(trajectory, k, &rest);
            let at = PLANNER.robot().ee_pose(&q, Hand(0)).position;
            (seconds(&points[k].time_from_start), at)
        })
        .collect()
}

/// The hand's fastest speed between waypoints, m/s.
fn fastest(path: &[(f64, Vec3)]) -> f64 {
    path.windows(2)
        .map(|w| f64::from((w[1].1 - w[0].1).length()) / (w[1].0 - w[0].0))
        .fold(0.0, f64::max)
}

/// How far `p` is from the segment from `a` to `b`.
fn off_segment(p: Vec3, a: Vec3, b: Vec3) -> f32 {
    let along = (p - a).dot(b - a) / (b - a).length_squared();
    (p - (a + (b - a) * along.clamp(0.0, 1.0))).length()
}

/// A matrix in which `object` and each of `links` may touch as `allowed` says, and nothing else.
fn allowing(object: &str, links: &[&str], allowed: bool) -> AllowedCollisionMatrix {
    let names: Vec<String> = [object]
        .iter()
        .chain(links)
        .map(|n| n.to_string())
        .collect();
    let entry_values = (0..names.len())
        .map(|i| AllowedCollisionEntry {
            enabled: (0..names.len())
                .map(|j| (i == 0) != (j == 0) && allowed)
                .collect(),
        })
        .collect();
    AllowedCollisionMatrix {
        entry_names: names,
        entry_values,
        ..Default::default()
    }
}

/// A straight move of panda_link8 to `goal`, as Pilz's LIN asks for one.
fn lin(goal: Pose) -> MotionPlanRequest {
    MotionPlanRequest {
        planner_id: "LIN".into(),
        ..request("panda_arm", vec![pose_goal("panda_link8", "world", goal)])
    }
}

fn seconds(d: &ros_env::builtin_interfaces::msg::Duration) -> f64 {
    f64::from(d.sec) + f64::from(d.nanosec) * 1e-9
}

/// Joints in the robot's order: the arm, then the fingers.
fn full(arm: &[f64]) -> Vec<f32> {
    arm.iter().map(|&v| v as f32).chain([0.02]).collect()
}

#[test]
fn joint_goals_return_the_groups_trajectory_from_start_to_goal() {
    let goal = [0.8, -0.3, 0.2, -1.8, 0.1, 1.9, 0.5];
    let answer = plan(
        &request("panda_arm", vec![joint_goal(&ARM, &goal)]),
        &scene(vec![]),
        &READY,
    );
    succeeded(&answer);
    let t = &answer.trajectory.joint_trajectory;
    assert_eq!(t.joint_names, ARM);
    let first = &t.points[0].positions;
    let last = &t.points.last().unwrap().positions;
    for j in 0..7 {
        assert!(
            (first[j] - READY[j]).abs() < 1e-5,
            "start {j}: {}",
            first[j]
        );
        assert!((last[j] - goal[j]).abs() < 1e-4, "goal {j}: {}", last[j]);
    }
    // Waypoint spacing is adaptive: every interval stays under the 20 ms limit, and the final
    // waypoint is at the end, at rest.
    let times: Vec<f64> = t
        .points
        .iter()
        .map(|p| seconds(&p.time_from_start))
        .collect();
    assert!(
        times.len() > 10 && times.windows(2).all(|w| w[1] > w[0]),
        "{times:?}"
    );
    assert!(
        times.windows(2).all(|w| w[1] - w[0] <= 0.02 + 1e-6),
        "{times:?}"
    );
    assert!(
        t.points
            .last()
            .unwrap()
            .velocities
            .iter()
            .all(|v| v.abs() < 1e-4)
    );
    assert_eq!(
        answer.trajectory_start.joint_state.name,
        PLANNER.robot().joint_names()
    );
}

#[test]
fn groups_resolve_through_the_srdf() {
    let names = |group: &str, goal: Constraints| {
        let answer = plan(&request(group, vec![goal]), &scene(vec![]), &READY);
        succeeded(&answer);
        answer.trajectory.joint_trajectory.joint_names
    };
    assert_eq!(
        names("hand", joint_goal(&["panda_finger_joint1"], &[0.035])),
        ["panda_finger_joint1"]
    );
    let fingers = plan(
        &request("hand", vec![joint_goal(&["panda_finger_joint1"], &[0.035])]),
        &scene(vec![]),
        &READY,
    );
    let last = &fingers
        .trajectory
        .joint_trajectory
        .points
        .last()
        .unwrap()
        .positions;
    assert!((last[0] - 0.035).abs() < 1e-5, "{last:?}");
    let mut all = ARM.to_vec();
    all.push("panda_finger_joint1");
    let values = [READY.as_slice(), &[0.035]].concat();
    let both = names(
        "panda_arm_hand",
        joint_goal(&all, &[values[..6].to_vec(), vec![1.0, 0.035]].concat()),
    );
    assert_eq!(both, all);
    // A group's goal may name other joints only where they are.
    let mut arm_and_finger = joint_goal(&ARM, &READY);
    arm_and_finger
        .joint_constraints
        .extend(joint_goal(&["panda_finger_joint1"], &[0.02]).joint_constraints);
    arm_and_finger.joint_constraints[6].position = 1.2;
    assert_eq!(names("panda_arm", arm_and_finger), ARM);
}

#[test]
fn pose_goals_end_at_the_pose() {
    let target_q = full(&[0.4, -0.2, 0.1, -2.0, 0.2, 1.8, 0.3]);
    let target = PLANNER.robot().ee_pose(&target_q, Hand(0));
    for frame in ["world", "panda_link0", ""] {
        let answer = plan(
            &request("panda_arm", vec![pose_goal("panda_link8", frame, target)]),
            &scene(vec![]),
            &READY,
        );
        succeeded(&answer);
        let last = answer.trajectory.joint_trajectory.points.len() - 1;
        let reached = PLANNER
            .robot()
            .ee_pose(&waypoint(&answer, last, &full(&READY)), Hand(0));
        assert!(
            (reached.position - target.position).length() < 2e-3,
            "{frame}: {:?}",
            reached.position
        );
        assert!(
            reached.rotation.angle_between(target.rotation) < 2e-2,
            "{frame}"
        );
    }
    // A point 10 cm along the link's z axis reaches the target: the link stops short of it.
    let mut offset = pose_goal("panda_link8", "world", target);
    offset.position_constraints[0].target_point_offset.z = 0.1;
    let answer = plan(&request("panda_arm", vec![offset]), &scene(vec![]), &READY);
    succeeded(&answer);
    let last = answer.trajectory.joint_trajectory.points.len() - 1;
    let reached = PLANNER
        .robot()
        .ee_pose(&waypoint(&answer, last, &full(&READY)), Hand(0));
    let point = reached.position + reached.rotation * Vec3::new(0.0, 0.0, 0.1);
    assert!((point - target.position).length() < 2e-3, "{point:?}");
}

#[test]
fn several_goals_end_at_the_nearest() {
    let near = [0.2, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785];
    let far = [-2.0, 0.3, 1.0, -1.0, -1.5, 2.5, -1.0];
    let goals = vec![joint_goal(&ARM, &far), joint_goal(&ARM, &near)];
    let answer = plan(&request("panda_arm", goals), &scene(vec![]), &READY);
    succeeded(&answer);
    let last = &answer
        .trajectory
        .joint_trajectory
        .points
        .last()
        .unwrap()
        .positions;
    assert!((last[0] - near[0]).abs() < 1e-4, "{last:?}");
}

#[test]
fn independent_arms_choose_the_shorter_returned_trajectory() {
    // Two tips share rail 0's clock while the cart on rail 1 can arrive independently.
    let mut urdf = String::from(r#"<robot name="carriages"><link name="base"/>"#);
    for (i, offset) in [0, 2].into_iter().enumerate() {
        write!(urdf, r#"
          <link name="rail{i}"/>
          <link name="cart{i}"><collision><geometry><sphere radius="0.11"/></geometry></collision></link>
          <joint name="x{i}" type="prismatic"><parent link="base"/><child link="rail{i}"/>
            <origin xyz="0 {offset} 0"/><axis xyz="1 0 0"/><limit lower="-1.4" upper="1.4" effort="1" velocity="2"/></joint>
          <joint name="y{i}" type="prismatic"><parent link="rail{i}"/><child link="cart{i}"/>
            <axis xyz="0 1 0"/><limit lower="-1.4" upper="1.4" effort="1" velocity="2"/></joint>"#).unwrap();
    }
    urdf.push_str("</robot>");
    let options = PlannerOptions {
        ee_links: ["rail0", "cart0", "cart1"].map(String::from).into(),
        ..Default::default()
    };
    let planner = Planner::try_new(&urdf, None, &options).unwrap();
    let names = ["x0", "y0", "x1", "y1"];
    let start = state(&names, &[0.0; 4]);
    let run = |goals| {
        let answer = planner.plan(&request("", goals), &scene(vec![]), Some(&start));
        succeeded(&answer);
        answer
    };

    // The one-axis goal lies between the two lengths of the multi-axis move:
    // its returned spline is shorter, but following its separate clocks travels farther.
    let multi = joint_goal(&names, &[0.6, 0.14, 0.025, 0.0]);
    let single = joint_goal(&names, &[0.6183, 0.0, 0.0, 0.0]);
    let shorter = run(vec![multi.clone()]);
    assert!(path_length(&shorter) < path_length(&run(vec![single.clone()])));
    let expected = shorter.trajectory.joint_trajectory.points.last().unwrap();
    let chosen = run(vec![single, multi]).trajectory.joint_trajectory;
    assert_eq!(chosen.points.last().unwrap().positions, expected.positions);
}

#[test]
fn obstacles_in_the_scene_are_avoided() {
    let start = [-1.0, 0.3, 0.0, -1.8, 0.0, 2.1, 0.785];
    let goal = [1.0, 0.3, 0.0, -1.8, 0.0, 2.1, 0.785];
    // A wall in front of the robot, between the two reaches.
    let wall = cuboid("wall", "world", [0.55, 0.0, 0.3], [0.1, 0.3, 0.6]);
    let robot = PLANNER.robot();
    let meshes = MeshModel::try_new(robot).unwrap();
    let world = World::new(vec![Obstacle::cuboid(
        Vec3::new(0.55, 0.0, 0.3),
        Vec3::new(0.05, 0.15, 0.3),
    )]);
    let clear = |q: &[f32]| {
        meshes
            .clearance(std::slice::from_ref(&world), &[WorldId(0)], q)
            .unwrap()[0]
            .world
    };
    // The straight line between them goes through the wall.
    let (a, b) = (full(&start), full(&goal));
    let middle: Vec<f32> = a.iter().zip(&b).map(|(x, y)| 0.5 * (x + y)).collect();
    // Clearance is zero where meshes touch or overlap.
    assert!(clear(&a) > 0.0 && clear(&b) > 0.0 && clear(&middle) == 0.0);

    let answer = plan(
        &request("panda_arm", vec![joint_goal(&ARM, &goal)]),
        &scene(vec![wall]),
        &start,
    );
    succeeded(&answer);
    for k in 0..answer.trajectory.joint_trajectory.points.len() {
        let q = waypoint(&answer, k, &a);
        assert!(clear(&q) > 0.0, "waypoint {k} touches the wall");
    }
}

#[test]
fn closed_meshes_are_obstacles_and_open_ones_are_refused() {
    let start = [-1.0, 0.3, 0.0, -1.8, 0.0, 2.1, 0.785];
    let goal = [1.0, 0.3, 0.0, -1.8, 0.0, 2.1, 0.785];
    // The same wall as a closed triangle mesh: a box's 8 corners, 12 triangles facing out.
    let (h, c) = ([0.05, 0.15, 0.3], [0.55, 0.0, 0.3]);
    let vertices = (0..8)
        .map(|i| geometry::Point {
            x: c[0] + if i & 1 == 0 { -h[0] } else { h[0] },
            y: c[1] + if i & 2 == 0 { -h[1] } else { h[1] },
            z: c[2] + if i & 4 == 0 { -h[2] } else { h[2] },
        })
        .collect();
    let faces = [
        [0, 2, 3, 1],
        [4, 5, 7, 6],
        [0, 1, 5, 4],
        [2, 6, 7, 3],
        [0, 4, 6, 2],
        [1, 3, 7, 5],
    ];
    let triangles: Vec<MeshTriangle> = faces
        .iter()
        .flat_map(|&[a, b, c, d]| [[a, b, c], [a, c, d]])
        .map(|vertex_indices| MeshTriangle { vertex_indices })
        .collect();
    let mesh = |triangles: Vec<MeshTriangle>| {
        let mut object = CollisionObject {
            id: "wall".into(),
            operation: CollisionObject::ADD,
            ..Default::default()
        };
        object.header.frame_id = "world".into();
        object.meshes.push(Mesh {
            triangles,
            vertices: vec![],
        });
        object.meshes[0].vertices.clone_from(&vertices);
        object.mesh_poses.push(geometry::Pose::default());
        object
    };
    let blocked = |objects| {
        plan(
            &request("panda_arm", vec![joint_goal(&ARM, &goal)]),
            &scene(objects),
            &start,
        )
    };
    let free = blocked(vec![]);
    succeeded(&free);
    let with_mesh = blocked(vec![mesh(triangles.clone())]);
    succeeded(&with_mesh);
    // The wall makes the robot go around it: the path gets longer.
    assert!(
        path_length(&with_mesh) > path_length(&free) + 0.1,
        "{} vs {}",
        path_length(&with_mesh),
        path_length(&free)
    );

    let open = blocked(vec![mesh(triangles[..10].to_vec())]);
    assert_eq!(
        open.error_code.val,
        Code::INVALID_OBJECT_NAME,
        "{}",
        open.error_code.message
    );
}

#[test]
fn frames_resolve_to_links_and_fixed_transforms() {
    // 11 cm behind the hand, on the wrist; taken as world coordinates, below the robot's base and
    // clear.
    let (behind, size) = ([0.0, 0.0, -0.11], [0.1, 0.1, 0.1]);
    let goal = joint_goal(&ARM, &[0.2, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]);
    let outcome =
        |s: &PlanningScene| plan(&request("panda_arm", vec![goal.clone()]), s, &READY).error_code;
    let in_world = outcome(&scene(vec![cuboid("box", "world", behind, size)]));
    assert_eq!(in_world.val, Code::SUCCESS, "{}", in_world.message);
    let on_arm = outcome(&scene(vec![cuboid("box", "panda_hand", behind, size)]));
    assert_eq!(
        on_arm.val,
        Code::START_STATE_IN_COLLISION,
        "{}",
        on_arm.message
    );

    // The same box in a frame the scene places at the hand.
    let hand = PLANNER
        .robot()
        .link_pose(&full(&READY), "panda_hand")
        .unwrap();
    let mut placed = scene(vec![cuboid("box", "table", behind, size)]);
    let mut table = geometry::TransformStamped {
        child_frame_id: "table".into(),
        ..Default::default()
    };
    table.header.frame_id = "world".into();
    let p = pose_msg(hand);
    table.transform.translation = geometry::Vector3 {
        x: p.position.x,
        y: p.position.y,
        z: p.position.z,
    };
    table.transform.rotation = p.orientation;
    placed.fixed_frame_transforms.push(table);
    let answer = outcome(&placed);
    assert_eq!(
        answer.val,
        Code::START_STATE_IN_COLLISION,
        "{}",
        answer.message
    );

    // A box and a cylinder 10 cm beside the hand (along its fingers' axis) leave the start free.
    let side = hand.rotation * Vec3::Y;
    let near = |d: f32| hand.position + side * d;
    let block = near(0.3);
    let beside_box = cuboid(
        "box",
        "world",
        [block.x, block.y, block.z].map(f64::from),
        [0.2, 0.2, 0.2],
    );
    let mut beside_cylinder = cuboid("can", "world", [0.0; 3], [0.1; 3]);
    let can = near(0.25);
    beside_cylinder.primitives[0] = SolidPrimitive {
        type_: SolidPrimitive::CYLINDER,
        dimensions: [0.3, 0.05].as_slice().try_into().unwrap(),
        ..Default::default()
    };
    beside_cylinder.primitive_poses[0] = pose_msg(Pose {
        position: can,
        rotation: Quat::IDENTITY,
    });
    for object in [beside_box, beside_cylinder] {
        let answer = plan(
            &request("panda_arm", vec![goal.clone()]),
            &scene(vec![object.clone()]),
            &READY,
        );
        assert_ne!(
            answer.error_code.val,
            Code::START_STATE_IN_COLLISION,
            "{}: {}",
            object.id,
            answer.error_code.message
        );
    }

    let unknown = plan(
        &request("panda_arm", vec![goal]),
        &scene(vec![cuboid("box", "nowhere", [0.0; 3], [0.1; 3])]),
        &READY,
    );
    assert_eq!(unknown.error_code.val, Code::FRAME_TRANSFORM_FAILURE);
}

#[test]
fn a_moving_base_places_the_planning_frame() {
    let hand = FLOATING
        .robot()
        .link_pose(&full(&READY), "panda_hand")
        .unwrap()
        .position;
    let request = request(
        "panda_arm",
        vec![joint_goal(
            &ARM,
            &[0.2, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785],
        )],
    );
    // A box 1 m along x from the hand, given in the world frame.
    let box_scene = scene(vec![cuboid(
        "box",
        "world",
        [hand.x + 1.0, hand.y, hand.z].map(f64::from),
        [0.1; 3],
    )]);
    succeeded(&FLOATING.plan(&request, &box_scene, Some(&current(&READY))));
    // With the robot standing 1 m along x in the world, the box is at its hand.
    let mut moved = box_scene;
    let mut base = geometry::Transform::default();
    base.translation.x = 1.0;
    moved.robot_state.multi_dof_joint_state.joint_names = vec!["virtual_joint".into()];
    moved.robot_state.multi_dof_joint_state.transforms = vec![base];
    let hit = FLOATING.plan(&request, &moved, Some(&current(&READY)));
    assert_eq!(
        hit.error_code.val,
        Code::START_STATE_IN_COLLISION,
        "{}",
        hit.error_code.message
    );
}

#[test]
fn attached_objects_move_with_their_link() {
    // A long bar held in the hand; a post beside the hand that the bare hand clears but the bar
    // hits.
    let hand = PLANNER
        .robot()
        .link_pose(&full(&READY), "panda_hand")
        .unwrap();
    let beside = hand.position + hand.rotation * Vec3::new(0.0, 0.3, 0.1);
    let post = cuboid(
        "post",
        "world",
        [beside.x, beside.y, beside.z].map(f64::from),
        [0.05, 0.05, 0.05],
    );
    let goal = joint_goal(&ARM, &[0.2, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]);
    let free = plan(
        &request("panda_arm", vec![goal.clone()]),
        &scene(vec![post.clone()]),
        &READY,
    );
    succeeded(&free);

    let mut holding = scene(vec![post]);
    let bar = cuboid("bar", "panda_hand", [0.0, 0.0, 0.1], [0.04, 0.7, 0.04]);
    holding
        .robot_state
        .attached_collision_objects
        .push(AttachedCollisionObject {
            link_name: "panda_hand".into(),
            object: bar,
            touch_links: vec!["panda_leftfinger".into(), "panda_rightfinger".into()],
            ..Default::default()
        });
    let held = plan(&request("panda_arm", vec![goal]), &holding, &READY);
    assert_eq!(
        held.error_code.val,
        Code::START_STATE_IN_COLLISION,
        "{}",
        held.error_code.message
    );
}

#[test]
fn velocity_scaling_slows_the_motion() {
    let goal = [0.8, -0.3, 0.2, -1.8, 0.1, 1.9, 0.5];
    let timing = |scale: f64| {
        let mut r = request("panda_arm", vec![joint_goal(&ARM, &goal)]);
        (
            r.max_velocity_scaling_factor,
            r.max_acceleration_scaling_factor,
        ) = (scale, scale * scale);
        let answer = plan(&r, &scene(vec![]), &READY);
        succeeded(&answer);
        let points = &answer.trajectory.joint_trajectory.points;
        let duration = seconds(&points.last().unwrap().time_from_start);
        let largest_gap = points
            .windows(2)
            .map(|w| seconds(&w[1].time_from_start) - seconds(&w[0].time_from_start))
            .fold(0.0, f64::max);
        (duration, points.len(), largest_gap)
    };
    let (full_speed, slow) = (timing(1.0), timing(0.1));
    assert!(
        slow.0 > 9.5 * full_speed.0 && slow.0 < 10.5 * full_speed.0,
        "{} vs {}",
        slow.0,
        full_speed.0
    );
    assert_eq!(
        slow.1, full_speed.1,
        "sample count changed with speed scale"
    );
    assert!(
        full_speed.2 <= 0.02 + 1e-6 && slow.2 <= 0.2 + 1e-6,
        "maximum gaps: {} and {}",
        full_speed.2,
        slow.2
    );
}

#[test]
fn refusals_carry_moveit_codes() {
    let goal = joint_goal(&ARM, &[0.2, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]);
    let code = |r: &MotionPlanRequest, start: &[f64]| plan(r, &scene(vec![]), start).error_code.val;

    assert_eq!(
        code(&request("legs", vec![goal.clone()]), &READY),
        Code::INVALID_GROUP_NAME
    );
    // What the request asks for is refused before the scene is looked at.
    let blocked = scene(vec![on_the_fingers()]);
    let asking_legs = plan(&request("legs", vec![goal.clone()]), &blocked, &READY);
    assert_eq!(asking_legs.error_code.val, Code::INVALID_GROUP_NAME);
    assert_eq!(
        code(&request("panda_arm", vec![]), &READY),
        Code::INVALID_GOAL_CONSTRAINTS
    );
    let partial = joint_goal(&ARM[..6], &READY[..6]);
    assert_eq!(
        code(&request("panda_arm", vec![partial]), &READY),
        Code::INVALID_GOAL_CONSTRAINTS
    );
    let beyond = joint_goal(&ARM, &[3.5, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]);
    assert_eq!(
        code(&request("panda_arm", vec![beyond]), &READY),
        Code::INVALID_GOAL_CONSTRAINTS
    );
    let mut moves_finger = goal.clone();
    moves_finger
        .joint_constraints
        .extend(joint_goal(&["panda_finger_joint1"], &[0.04]).joint_constraints);
    assert_eq!(
        code(&request("panda_arm", vec![moves_finger]), &READY),
        Code::INVALID_GOAL_CONSTRAINTS
    );

    let mut constrained = request("panda_arm", vec![goal.clone()]);
    constrained.path_constraints = joint_goal(&ARM, &READY);
    assert_eq!(code(&constrained, &READY), Code::INVALID_GOAL_CONSTRAINTS);

    // Far out of reach.
    let away = Pose {
        position: Vec3::new(3.0, 0.0, 0.5),
        rotation: Quat::IDENTITY,
    };
    assert_eq!(
        code(
            &request("panda_arm", vec![pose_goal("panda_link8", "world", away)]),
            &READY
        ),
        Code::NO_IK_SOLUTION
    );
    let wrong_link = pose_goal("panda_link3", "world", away);
    assert_eq!(
        code(&request("panda_arm", vec![wrong_link]), &READY),
        Code::INVALID_GOAL_CONSTRAINTS
    );

    // Starts a hair outside a limit are moved onto it; farther out they are invalid.
    let mut hair = READY;
    hair[3] = 0.0873 + 5e-4;
    assert_eq!(
        code(&request("panda_arm", vec![goal.clone()]), &hair),
        Code::SUCCESS
    );
    hair[3] = 0.0873 + 0.05;
    assert_eq!(
        code(&request("panda_arm", vec![goal.clone()]), &hair),
        Code::INVALID_ROBOT_STATE
    );
    // A goal inside a box.
    let turned = [1.5, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785];
    let p = PLANNER
        .robot()
        .link_pose(&full(&turned), "panda_hand")
        .unwrap()
        .position;
    let at_goal = scene(vec![cuboid(
        "box",
        "world",
        [p.x, p.y, p.z].map(f64::from),
        [0.1; 3],
    )]);
    let into = plan(
        &request("panda_arm", vec![joint_goal(&ARM, &turned)]),
        &at_goal,
        &READY,
    );
    assert_eq!(
        into.error_code.val,
        Code::GOAL_IN_COLLISION,
        "{}",
        into.error_code.message
    );
    // No time to search round a wall.
    let start = [-1.0, 0.3, 0.0, -1.8, 0.0, 2.1, 0.785];
    let mut hurried = request(
        "panda_arm",
        vec![joint_goal(&ARM, &[1.0, 0.3, 0.0, -1.8, 0.0, 2.1, 0.785])],
    );
    hurried.allowed_planning_time = 1e-6;
    let wall = scene(vec![cuboid(
        "wall",
        "world",
        [0.55, 0.0, 0.3],
        [0.1, 0.3, 0.6],
    )]);
    assert_eq!(
        plan(&hurried, &wall, &start).error_code.val,
        Code::TIMED_OUT
    );

    let missing = PLANNER.plan(
        &request("panda_arm", vec![goal]),
        &scene(vec![]),
        Some(&state(&ARM[..3], &READY[..3])),
    );
    assert_eq!(
        missing.error_code.val,
        Code::INVALID_ROBOT_STATE,
        "{}",
        missing.error_code.message
    );
}

#[test]
fn ik_finds_a_configuration_at_the_pose() {
    let target = PLANNER
        .robot()
        .ee_pose(&full(&[0.4, -0.2, 0.1, -2.0, 0.2, 1.8, 0.3]), Hand(0));
    let mut ik = PositionIKRequest {
        group_name: "panda_arm".into(),
        ik_link_name: "panda_link8".into(),
        ..Default::default()
    };
    ik.pose_stamped.header.frame_id = "world".into();
    ik.pose_stamped.pose = pose_msg(target);
    let (solution, error) = PLANNER.ik(&ik, Some(&current(&READY)));
    assert_eq!(error.val, Code::SUCCESS, "{}", error.message);
    let q: Vec<f32> = solution
        .joint_state
        .position
        .iter()
        .map(|&v| v as f32)
        .collect();
    let reached = PLANNER.robot().ee_pose(&q, Hand(0));
    assert!((reached.position - target.position).length() < 2e-3);

    for value in [3.5, f64::NAN] {
        let mut seed = READY;
        seed[0] = value;
        let (solution, error) = PLANNER.ik(&ik, Some(&current(&seed)));
        assert_eq!(error.val, Code::INVALID_ROBOT_STATE, "{}", error.message);
        assert!(error.message.contains("panda_joint1"));
        assert!(solution.joint_state.position.is_empty());
    }

    ik.ik_link_name = "panda_link3".into();
    assert_eq!(
        PLANNER.ik(&ik, Some(&current(&READY))).1.val,
        Code::INVALID_LINK_NAME
    );
}

#[test]
fn ik_checks_the_payload_against_workcell_fixtures() {
    let down = PLANNER.robot().ee_pose(&full(&READY), Hand(0)).rotation;
    let target = Pose::new(Vec3::new(0.3, 0.3, 0.4), down);
    let mut ik = PositionIKRequest {
        group_name: "panda_arm".into(),
        ik_link_name: "panda_link8".into(),
        ..Default::default()
    };
    ik.pose_stamped.header.frame_id = "panda_link0".into();
    ik.pose_stamped.pose = pose_msg(target);
    let current = current(&READY);
    let (_, bare) = CELL.ik(&ik, Some(&current));
    assert_eq!(bare.val, Code::SUCCESS, "{}", bare.message);

    // At the requested hand pose the attached box is centered inside the workcell wall.
    let offset = down.inverse() * (Vec3::from_array(WALL.0.map(|v| v as f32)) - target.position);
    let link = "panda_link8";
    ik.robot_state
        .attached_collision_objects
        .push(AttachedCollisionObject {
            link_name: link.into(),
            object: cuboid("payload", link, offset.to_array().map(f64::from), [0.06; 3]),
            ..Default::default()
        });
    let (_, clear) = PLANNER.ik(&ik, Some(&current));
    assert_eq!(clear.val, Code::SUCCESS, "{}", clear.message);
    let (solution, blocked) = CELL.ik(&ik, Some(&current));
    assert_eq!(blocked.val, Code::NO_IK_SOLUTION, "{}", blocked.message);
    assert!(solution.joint_state.position.is_empty());
}

/// IK and pose goals move only their group's joints, as MoveIt's do: with a group that leaves out
/// the first joint, `compute_ik` and a plan to a pose it reaches with that joint where the start
/// has it keep it there.
#[test]
fn ik_and_pose_goals_keep_the_joints_outside_their_group() {
    let upper = panda(&SRDF.replace(
        r#"<group name="hand">"#,
        r#"<group name="upper_arm"><chain base_link="panda_link1" tip_link="panda_link8"/></group>
  <group name="hand">"#,
    ));
    let start = [0.3, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785];
    let target = upper
        .robot()
        .ee_pose(&full(&[0.3, -0.5, 0.2, -2.0, 0.1, 1.7, 0.6]), Hand(0));
    let mut ik = PositionIKRequest {
        group_name: "upper_arm".into(),
        ik_link_name: "panda_link8".into(),
        ..Default::default()
    };
    ik.pose_stamped.header.frame_id = "world".into();
    ik.pose_stamped.pose = pose_msg(target);
    let (solution, error) = upper.ik(&ik, Some(&current(&start)));
    assert_eq!(error.val, Code::SUCCESS, "{}", error.message);
    let q: Vec<f32> = solution
        .joint_state
        .position
        .iter()
        .map(|&v| v as f32)
        .collect();
    assert_eq!(
        q[0], start[0] as f32,
        "IK moved the joint outside its group"
    );
    assert!((upper.robot().ee_pose(&q, Hand(0)).position - target.position).length() < 2e-3);

    let request = request("upper_arm", vec![pose_goal("panda_link8", "world", target)]);
    let answer = upper.plan(&request, &scene(vec![]), Some(&current(&start)));
    succeeded(&answer);
    assert_eq!(answer.trajectory.joint_trajectory.joint_names, ARM[1..]);
    let last = answer.trajectory.joint_trajectory.points.len() - 1;
    let reached = upper
        .robot()
        .ee_pose(&waypoint(&answer, last, &full(&start)), Hand(0));
    assert!((reached.position - target.position).length() < 2e-3);
}

/// The hand's z axis within `tilt` of where it points at `pose`, turning about it freely, as MoveIt
/// asks for an upright hand: x and y tolerances in XYZ Euler angles, z free.
fn upright(link: &str, frame: &str, pose: Pose, tilt: f64) -> OrientationConstraint {
    let mut o = OrientationConstraint {
        link_name: link.into(),
        orientation: pose_msg(pose).orientation,
        absolute_x_axis_tolerance: tilt,
        absolute_y_axis_tolerance: tilt,
        absolute_z_axis_tolerance: std::f64::consts::PI,
        weight: 1.0,
        ..Default::default()
    };
    o.header.frame_id = frame.into();
    o
}

/// The hand's origin within a box of `size` around `center`, axis-aligned in `frame`.
fn boxed(link: &str, frame: &str, center: Vec3, size: [f64; 3]) -> PositionConstraint {
    let mut p = PositionConstraint {
        link_name: link.into(),
        weight: 1.0,
        ..Default::default()
    };
    p.header.frame_id = frame.into();
    p.constraint_region.primitives.push(SolidPrimitive {
        type_: SolidPrimitive::BOX,
        dimensions: size.as_slice().try_into().unwrap(),
        ..Default::default()
    });
    p.constraint_region
        .primitive_poses
        .push(pose_msg(Pose::new(center, Quat::IDENTITY)));
    p
}

/// A frame the scene places at `pose`, as a fixed frame transform from the planning frame.
fn fixed_frame(name: &str, pose: Pose) -> geometry::TransformStamped {
    let mut frame = geometry::TransformStamped {
        child_frame_id: name.into(),
        ..Default::default()
    };
    frame.header.frame_id = "world".into();
    let p = pose_msg(pose);
    frame.transform.translation = geometry::Vector3 {
        x: p.position.x,
        y: p.position.y,
        z: p.position.z,
    };
    frame.transform.rotation = p.orientation;
    frame
}

/// A reach to the side that turns the hand about the vertical: within path constraints, the hand
/// stays within 0.03 rad of pointing down (the x tolerance; y allows 0.6) and within 1.5 cm of its
/// start's height at every waypoint, where the same reach planned without them leaves both. The
/// orientation is given in a frame tilted 0.4 rad, and the box in a frame 5 cm up and to the side,
/// so that either taken in the planning frame breaks the start.
#[test]
fn path_constraints_keep_the_hand_within_them() {
    let start = full(&READY);
    let hand = PLANNER.robot().ee_pose(&start, Hand(0));
    let goal = Pose::new(
        hand.position + Vec3::new(0.15, 0.4, 0.0),
        Quat::from_rotation_z(1.0) * hand.rotation,
    );
    let tilted = Pose::new(Vec3::new(0.1, 0.0, 0.2), Quat::from_rotation_x(0.4));
    let shifted = Pose::new(Vec3::new(0.0, 0.1, 0.05), Quat::IDENTITY);
    let mut frames = scene(vec![]);
    frames.fixed_frame_transforms = vec![
        fixed_frame("tilted", tilted),
        fixed_frame("shifted", shifted),
    ];
    let free = request("panda_arm", vec![pose_goal("panda_link8", "world", goal)]);
    let mut kept = free.clone();
    let in_tilted = Pose::new(Vec3::ZERO, tilted.rotation.inverse() * hand.rotation);
    let mut down = upright("panda_link8", "tilted", in_tilted, 0.03);
    down.absolute_y_axis_tolerance = 0.6;
    kept.path_constraints.orientation_constraints = vec![down];
    kept.path_constraints.position_constraints = vec![boxed(
        "panda_link8",
        "shifted",
        hand.position - shifted.position,
        [10.0, 10.0, 0.03],
    )];
    // The most the hand tilts from pointing down, and strays from its start's height.
    let most = |answer: &Answer| {
        succeeded(answer);
        let points = answer.trajectory.joint_trajectory.points.len();
        (0..points)
            .map(|k| {
                PLANNER
                    .robot()
                    .ee_pose(&waypoint(answer, k, &start), Hand(0))
            })
            .map(|at| {
                let tilt = (at.rotation * Vec3::Z).angle_between(hand.rotation * Vec3::Z);
                (tilt, (at.position.z - hand.position.z).abs())
            })
            .fold((0.0f32, 0.0f32), |m, (t, z)| (m.0.max(t), m.1.max(z)))
    };
    let (tilt, height) = most(&plan(&kept, &frames, &READY));
    assert!(
        tilt <= 0.03 + 1e-3 && height <= 0.015 + 1e-3,
        "the hand tilts {tilt:.4} rad and strays {height:.3} m"
    );
    let (tilt, height) = most(&plan(&free, &frames, &READY));
    assert!(
        tilt > 0.03 && height > 0.015,
        "without the constraints the hand tilts only {tilt:.4} rad and strays {height:.3} m"
    );
}

/// A constrained request plans its nearest goal alone first: of two goals the upright hand reaches
/// by turning the base joint, the plan ends at the nearer.
#[test]
fn constrained_goals_are_planned_nearest_first() {
    let hand = PLANNER.robot().ee_pose(&full(&READY), Hand(0));
    let turned = |by: f64| {
        let mut q = READY;
        q[0] += by;
        q
    };
    let mut r = request(
        "panda_arm",
        vec![
            joint_goal(&ARM, &turned(1.2)),
            joint_goal(&ARM, &turned(0.3)),
        ],
    );
    r.path_constraints.orientation_constraints = vec![upright("panda_link8", "world", hand, 0.05)];
    let answer = plan(&r, &scene(vec![]), &READY);
    succeeded(&answer);
    let last = answer.trajectory.joint_trajectory.points.len() - 1;
    let end = waypoint(&answer, last, &full(&READY));
    assert!(
        (end[0] - turned(0.3)[0] as f32).abs() < 1e-3,
        "the plan ends with joint 1 at {}",
        end[0]
    );
}

/// In a motion sequence, items that keep the same path constraints are joined within their blend
/// radius, and the join keeps them too; items that keep different ones stop between them.
#[test]
fn sequences_keep_their_items_path_constraints() {
    let hand = PLANNER.robot().ee_pose(&full(&READY), Hand(0));
    // The base joint turned, then the hand lowered pointing down (joint 6 follows joints 2 and 4).
    let across = [0.5, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785];
    let lowered = [0.5, -0.585, 0.0, -2.556, 0.0, 1.971, 0.785];
    let down = upright("panda_link8", "world", hand, 0.02);
    let item = |q: &[f64; 7], kept: bool, radius: f64| {
        let mut r = request("panda_arm", vec![joint_goal(&ARM, q)]);
        if kept {
            r.path_constraints.orientation_constraints = vec![down.clone()];
        }
        (r, radius)
    };
    let joined = sequence(
        vec![item(&across, true, 0.05), item(&lowered, true, 0.0)],
        &scene(vec![]),
        &READY,
    );
    sequenced(&joined);
    let trajectory = &joined.planned_trajectories[0];
    assert!(
        !rests_at(trajectory, &across),
        "items with the same constraints stop between them"
    );
    let points = trajectory.joint_trajectory.points.len();
    let tilt = (0..points)
        .map(|k| {
            PLANNER
                .robot()
                .ee_pose(&joints_at(trajectory, k, &full(&READY)), Hand(0))
        })
        .map(|at| (at.rotation * Vec3::Z).angle_between(hand.rotation * Vec3::Z))
        .fold(0.0f32, f32::max);
    assert!(
        tilt <= 0.02 + 1e-3,
        "the joined motion tilts the hand {tilt:.4} rad"
    );
    let apart = sequence(
        vec![item(&across, true, 0.05), item(&lowered, false, 0.0)],
        &scene(vec![]),
        &READY,
    );
    sequenced(&apart);
    assert!(
        rests_at(&apart.planned_trajectories[0], &across),
        "items with different constraints are joined"
    );
}

/// A robot link that no joint moves is a fixed frame for path constraints: on a Panda standing on
/// a link of its own, a constraint in `panda_link0`, fixed to the stand, plans, and one in
/// `panda_link3` is refused.
#[test]
fn links_fixed_to_the_root_frame_path_constraints() {
    let urdf =
        std::fs::read_to_string(share().join("moveit_resources_panda_description/urdf/panda.urdf"))
            .unwrap();
    let stand = r#"<link name="stand"/>
  <joint name="stand_joint" type="fixed"><parent link="stand"/><child link="panda_link0"/><origin xyz="0 0 0.1"/></joint>
  <link name="panda_link0">"#;
    let urdf = urdf.replacen(r#"<link name="panda_link0">"#, stand, 1);
    assert!(
        urdf.contains("stand_joint"),
        "the URDF has no panda_link0 to stand"
    );
    let options = PlannerOptions {
        package_dirs: vec![share()],
        cache_dir: Some(std::env::temp_dir().join("batchplan-ros-tests")),
        ..Default::default()
    };
    let srdf = SRDF.replace(r#"child_link="panda_link0""#, r#"child_link="stand""#);
    let standing = Planner::try_new(&urdf, Some(&srdf), &options).unwrap();
    let hand = standing.robot().ee_pose(&full(&READY), Hand(0));
    let mut r = request("panda_arm", vec![joint_goal(&ARM, &BESIDE_READY)]);
    let in_link0 = Pose::new(Vec3::ZERO, hand.rotation);
    r.path_constraints.orientation_constraints =
        vec![upright("panda_link8", "panda_link0", in_link0, 0.05)];
    let answer = standing.plan(&r, &scene(vec![]), Some(&current(&READY)));
    succeeded(&answer);
    r.path_constraints.orientation_constraints[0]
        .header
        .frame_id = "panda_link3".into();
    let answer = standing.plan(&r, &scene(vec![]), Some(&current(&READY)));
    assert_eq!(
        answer.error_code.val,
        Code::FRAME_TRANSFORM_FAILURE,
        "{}",
        answer.error_code.message
    );
}

/// The ready pose with the base joint turned: the hand still points down.
const BESIDE_READY: [f64; 7] = [0.4, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785];

/// Path constraints batchplan cannot keep as asked, and ends that break them, are refused with
/// MoveIt's codes.
#[test]
fn path_constraints_it_cannot_keep_are_refused() {
    let start = full(&READY);
    let hand = PLANNER.robot().ee_pose(&start, Hand(0));
    let goal = joint_goal(&ARM, &[0.3, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]);
    let with = |o: Vec<OrientationConstraint>, p: Vec<PositionConstraint>| {
        let mut r = request("panda_arm", vec![goal.clone()]);
        r.path_constraints.orientation_constraints = o;
        r.path_constraints.position_constraints = p;
        r
    };
    let code = |r: &MotionPlanRequest| plan(r, &scene(vec![]), &READY).error_code.val;
    let level = upright("panda_link8", "world", hand, 0.05);
    assert_eq!(code(&with(vec![level.clone()], vec![])), Code::SUCCESS);

    let mut rotation_vector = level.clone();
    rotation_vector.parameterization = OrientationConstraint::ROTATION_VECTOR;
    let mut on_a_link = level.clone();
    on_a_link.header.frame_id = "panda_link3".into();
    let mut not_a_hand = level.clone();
    not_a_hand.link_name = "panda_link5".into();
    let mut twist_without_tilt = level.clone();
    (
        twist_without_tilt.absolute_x_axis_tolerance,
        twist_without_tilt.absolute_y_axis_tolerance,
        twist_without_tilt.absolute_z_axis_tolerance,
    ) = (2.0, 2.0, 0.1);
    let tipped = upright(
        "panda_link8",
        "world",
        Pose::new(hand.position, hand.rotation * Quat::from_rotation_x(0.3)),
        0.05,
    );
    let mut sphere = boxed("panda_link8", "world", hand.position, [1.0, 1.0, 1.0]);
    sphere.constraint_region.primitives[0] = SolidPrimitive {
        type_: SolidPrimitive::SPHERE,
        dimensions: [0.5].as_slice().try_into().unwrap(),
        ..Default::default()
    };
    let mut off_origin = boxed("panda_link8", "world", hand.position, [1.0, 1.0, 1.0]);
    off_origin.target_point_offset.z = 0.1;
    let mut turned_box = boxed("panda_link8", "world", hand.position, [1.0, 1.0, 1.0]);
    turned_box.constraint_region.primitive_poses[0] =
        pose_msg(Pose::new(hand.position, Quat::from_rotation_z(0.3)));
    let mut past_a_quarter = level.clone();
    (
        past_a_quarter.absolute_x_axis_tolerance,
        past_a_quarter.absolute_y_axis_tolerance,
    ) = (2.0, 2.0);
    let cases = [
        (
            with(vec![rotation_vector], vec![]),
            Code::INVALID_GOAL_CONSTRAINTS,
        ),
        (
            with(vec![past_a_quarter], vec![]),
            Code::INVALID_GOAL_CONSTRAINTS,
        ),
        (with(vec![on_a_link], vec![]), Code::FRAME_TRANSFORM_FAILURE),
        (with(vec![not_a_hand], vec![]), Code::INVALID_LINK_NAME),
        (
            with(vec![twist_without_tilt], vec![]),
            Code::INVALID_GOAL_CONSTRAINTS,
        ),
        (
            with(vec![tipped], vec![]),
            Code::START_STATE_VIOLATES_PATH_CONSTRAINTS,
        ),
        (with(vec![], vec![sphere]), Code::INVALID_GOAL_CONSTRAINTS),
        (
            with(vec![], vec![off_origin]),
            Code::INVALID_GOAL_CONSTRAINTS,
        ),
        (
            with(vec![], vec![turned_box]),
            Code::INVALID_GOAL_CONSTRAINTS,
        ),
    ];
    for (k, (r, expected)) in cases.iter().enumerate() {
        assert_eq!(code(r), *expected, "case {k}");
    }
    // The last joint turns the hand about its own z axis, the first about the vertical; the
    // fourth tilts it.
    let mut tilting = with(vec![level.clone()], vec![]);
    tilting.goal_constraints = vec![joint_goal(
        &ARM,
        &[0.0, -0.785, 0.0, -2.0, 0.0, 1.571, 0.785],
    )];
    assert_eq!(code(&tilting), Code::GOAL_VIOLATES_PATH_CONSTRAINTS);
    let mut unturned = level.clone();
    unturned.absolute_z_axis_tolerance = 0.3;
    let mut twisting = with(vec![unturned], vec![]);
    twisting.goal_constraints = vec![joint_goal(
        &ARM,
        &[0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 1.285],
    )];
    assert_eq!(code(&twisting), Code::GOAL_VIOLATES_PATH_CONSTRAINTS);
    let mut straight = with(vec![level], vec![]);
    straight.planner_id = "LIN".into();
    let target = Pose::new(hand.position + Vec3::new(0.0, 0.1, 0.0), hand.rotation);
    straight.goal_constraints = vec![pose_goal("panda_link8", "world", target)];
    assert_eq!(code(&straight), Code::INVALID_GOAL_CONSTRAINTS);
}

#[test]
fn joint_limits_files_give_the_limits_they_enable() {
    let limits = batchplan_ros::parse_joint_limits(
        "default_velocity_scaling_factor: 0.1\njoint_limits:\n  panda_joint1:\n    has_velocity_limits: true\n    max_velocity: 2.0\n    has_acceleration_limits: false\n    max_acceleration: 0.0\n  panda_joint2:\n    has_acceleration_limits: true\n    max_acceleration: 3.75\n",
    )
    .unwrap();
    assert_eq!(
        (
            limits["panda_joint1"].velocity,
            limits["panda_joint1"].acceleration
        ),
        (Some(2.0), None)
    );
    assert_eq!(
        (
            limits["panda_joint2"].velocity,
            limits["panda_joint2"].acceleration
        ),
        (None, Some(3.75))
    );
}

#[test]
fn planner_skips_unknown_joint_limits_and_keeps_planar_components() {
    let urdf = r#"<robot name="mobile">
      <link name="world"/>
      <link name="base"><collision><geometry><sphere radius="0.1"/></geometry></collision></link>
      <joint name="base_joint" type="planar">
        <parent link="world"/><child link="base"/><axis xyz="0 0 1"/>
      </joint>
    </robot>"#;
    let joint_limits = batchplan_ros::parse_joint_limits(
        r#"
joint_limits:
  base_joint_x: {has_position_limits: true, min_position: -1.0, max_position: 1.0}
  base_joint_y: {has_position_limits: true, min_position: -2.0, max_position: 2.0}
  base_joint_rx: {has_velocity_limits: true, max_velocity: 0.1}
  other_robot_joint: {has_velocity_limits: true, max_velocity: 0.1}
"#,
    )
    .unwrap();
    let options = PlannerOptions {
        joint_limits,
        ..Default::default()
    };
    let planner = Planner::try_new(urdf, None, &options).unwrap();
    let robot = planner.robot();
    for (name, limit) in [("base_joint_x", 1.0), ("base_joint_y", 2.0)] {
        let index = robot.joint_names().iter().position(|n| n == name).unwrap();
        assert_eq!(
            (robot.lower()[index], robot.upper()[index]),
            (-limit, limit)
        );
    }
}

#[test]
fn lin_moves_the_hand_in_a_straight_line() {
    let start = PLANNER.robot().ee_pose(&full(&READY), Hand(0));
    let goal = Pose::new(start.position + Vec3::new(0.1, 0.1, -0.2), start.rotation);
    let answer = plan(&lin(goal), &scene(vec![]), &READY);
    succeeded(&answer);
    let path = hand_path(&answer.trajectory, &READY);
    let off = path
        .iter()
        .map(|&(_, p)| off_segment(p, start.position, goal.position))
        .fold(0.0, f32::max);
    assert!(
        off < 2e-3,
        "the hand strays {:.1} mm from the line",
        off * 1e3
    );
    let end = path.last().unwrap().1;
    assert!((end - goal.position).length() < 2e-3);
    // A planned motion to the same pose leaves the line, so the check above tells them apart.
    let planned = plan(
        &request("panda_arm", vec![pose_goal("panda_link8", "world", goal)]),
        &scene(vec![]),
        &READY,
    );
    succeeded(&planned);
    let strays = hand_path(&planned.trajectory, &READY)
        .iter()
        .map(|&(_, p)| off_segment(p, start.position, goal.position))
        .fold(0.0, f32::max);
    assert!(
        strays > 5e-3,
        "the planned motion strays only {:.1} mm",
        strays * 1e3
    );

    // A box across the line, clear of the start and the goal, stops it; LIN takes no joint goals.
    let on_line = start.position.lerp(goal.position, 0.6);
    let across = cuboid("box", "world", on_line.to_array().map(f64::from), [0.04; 3]);
    let blocked = plan(&lin(goal), &scene(vec![across]), &READY);
    assert_eq!(blocked.error_code.val, Code::PLANNING_FAILED);
    assert!(
        blocked.error_code.message.contains("collide"),
        "{}",
        blocked.error_code.message
    );
    let joints = MotionPlanRequest {
        planner_id: "LIN".into(),
        ..request("panda_arm", vec![joint_goal(&ARM, &READY)])
    };
    assert_eq!(
        plan(&joints, &scene(vec![]), &READY).error_code.val,
        Code::INVALID_GOAL_CONSTRAINTS
    );
}

/// A block on the left finger at the ready pose.
fn on_the_fingers() -> CollisionObject {
    let at = PLANNER
        .robot()
        .link_pose(&full(&READY), "panda_leftfinger")
        .unwrap()
        .position;
    cuboid("block", "world", at.to_array().map(f64::from), [0.02; 3])
}

#[test]
fn the_allowed_collision_matrix_lets_links_touch_objects() {
    let block = on_the_fingers();
    let away = request(
        "panda_arm",
        vec![joint_goal(&ARM, &[0.3, -0.5, 0.0, -2.2, 0.0, 1.7, 0.785])],
    );
    let mut touching = scene(vec![block]);
    let code = |s: &PlanningScene| plan(&away, s, &READY).error_code.val;
    assert_eq!(code(&touching), Code::START_STATE_IN_COLLISION);
    // The refusal names the link and the object it is in.
    let refused = plan(&away, &touching, &READY).error_code.message;
    assert!(
        refused.starts_with("the start collides: panda_") && refused.contains(" mm into 'block'"),
        "{refused}"
    );
    let hand = ["panda_hand", "panda_leftfinger", "panda_rightfinger"];
    touching.allowed_collision_matrix = allowing("block", &hand, true);
    assert_eq!(code(&touching), Code::SUCCESS);
    // MoveIt reads a pair from the matrix's upper triangle: the block's row here, as it comes first.
    let mut upper = allowing("block", &hand, true);
    upper.entry_values[1..]
        .iter_mut()
        .for_each(|row| row.enabled[0] = false);
    touching.allowed_collision_matrix = upper;
    assert_eq!(code(&touching), Code::SUCCESS);
    let mut lower = allowing("block", &hand, true);
    lower.entry_values[0].enabled.fill(false);
    touching.allowed_collision_matrix = lower;
    assert_eq!(code(&touching), Code::START_STATE_IN_COLLISION);
    // A default entry lets every link touch the block...
    touching.allowed_collision_matrix = AllowedCollisionMatrix {
        default_entry_names: vec!["block".into()],
        default_entry_values: vec![true],
        ..Default::default()
    };
    assert_eq!(code(&touching), Code::SUCCESS);
    // ...unless an entry for the pair says otherwise.
    let defaults = touching.allowed_collision_matrix.clone();
    touching.allowed_collision_matrix = AllowedCollisionMatrix {
        default_entry_names: defaults.default_entry_names,
        default_entry_values: defaults.default_entry_values,
        ..allowing("block", &hand, false)
    };
    assert_eq!(code(&touching), Code::START_STATE_IN_COLLISION);
}

#[test]
fn a_cartesian_speed_cap_slows_the_hand() {
    let goal = [0.8, -0.3, 0.2, -1.8, 0.1, 1.9, 0.5];
    let free = request("panda_arm", vec![joint_goal(&ARM, &goal)]);
    let run = |r: &MotionPlanRequest| {
        let answer = plan(r, &scene(vec![]), &READY);
        succeeded(&answer);
        answer
    };
    let uncapped = fastest(&hand_path(&run(&free).trajectory, &READY));
    assert!(
        uncapped > 0.3,
        "the hand moves at only {uncapped} m/s uncapped"
    );
    let mut capped = MotionPlanRequest {
        cartesian_speed_limited_link: "panda_link8".into(),
        max_cartesian_speed: 0.1,
        ..free
    };
    let speed = fastest(&hand_path(&run(&capped).trajectory, &READY));
    assert!(speed < 0.1 * 1.02, "the hand reaches {speed} m/s");
    // With the joints slowed as well, both hold.
    (
        capped.max_velocity_scaling_factor,
        capped.max_acceleration_scaling_factor,
    ) = (0.3, 0.09);
    let slowed = run(&capped);
    let speed = fastest(&hand_path(&slowed.trajectory, &READY));
    assert!(speed < 0.1 * 1.02, "the hand reaches {speed} m/s");
    let robot = PLANNER.robot();
    let t = &slowed.trajectory.joint_trajectory;
    for point in &t.points {
        for (name, v) in t.joint_names.iter().zip(&point.velocities) {
            let j = robot.joint_names().iter().position(|n| n == name).unwrap();
            let limit = 0.3 * f64::from(robot.max_velocity()[j]);
            assert!(
                v.abs() <= limit * 1.001,
                "{name} at {v} rad/s, over {limit}"
            );
        }
    }
    capped.cartesian_speed_limited_link = "panda_link3".into();
    assert_eq!(
        plan(&capped, &scene(vec![]), &READY).error_code.val,
        Code::INVALID_LINK_NAME
    );
}

#[test]
fn cartesian_paths_follow_the_waypoints_as_far_as_they_reach() {
    let start = PLANNER.robot().ee_pose(&full(&READY), Hand(0));
    let down = Pose::new(start.position + Vec3::new(0.0, 0.0, -0.15), start.rotation);
    let across = Pose::new(down.position + Vec3::new(0.0, 0.15, 0.0), start.rotation);
    let mut asked = GetCartesianPath_Request {
        group_name: "panda_arm".into(),
        link_name: "panda_link8".into(),
        waypoints: vec![pose_msg(down), pose_msg(across)],
        max_cartesian_speed: 0.1,
        ..Default::default()
    };
    asked.header.frame_id = "world".into();
    let answer = PLANNER.cartesian_path(&asked, Some(&current(&READY)));
    assert_eq!(
        answer.error_code.val,
        Code::SUCCESS,
        "{}",
        answer.error_code.message
    );
    assert_eq!(answer.fraction, 1.0);
    let path = hand_path(&answer.solution, &READY);
    for &(_, p) in &path {
        let off = off_segment(p, start.position, down.position).min(off_segment(
            p,
            down.position,
            across.position,
        ));
        assert!(
            off < 2e-3,
            "the hand strays {:.1} mm from the lines",
            off * 1e3
        );
    }
    assert!((path.last().unwrap().1 - across.position).length() < 2e-3);
    assert!(fastest(&path) < 0.1 * 1.02);

    // A last waypoint out of reach: the trajectory covers what the arm reaches, and says how much.
    asked.waypoints.push(pose_msg(Pose::new(
        across.position + Vec3::new(2.0, 0.0, 0.0),
        start.rotation,
    )));
    let partial = PLANNER.cartesian_path(&asked, Some(&current(&READY)));
    assert_eq!(
        partial.error_code.val,
        Code::SUCCESS,
        "{}",
        partial.error_code.message
    );
    assert!(
        partial.fraction > 0.1 && partial.fraction < 1.0,
        "fraction {}",
        partial.fraction
    );
    let reached = hand_path(&partial.solution, &READY);
    assert!(
        reached
            .iter()
            .any(|&(_, p)| (p - across.position).length() < 2e-3)
    );
}

/// `items`, each a request and the blend radius of the join after it, planned as one sequence from
/// `start`.
fn sequence(
    items: Vec<(MotionPlanRequest, f64)>,
    scene: &PlanningScene,
    start: &[f64],
) -> MotionSequenceResponse {
    let items = items
        .into_iter()
        .map(|(req, blend_radius)| MotionSequenceItem { req, blend_radius })
        .collect();
    PLANNER.plan_sequence(
        &MotionSequenceRequest { items },
        scene,
        Some(&current(start)),
    )
}

fn sequenced(response: &MotionSequenceResponse) {
    assert_eq!(
        response.error_code.val,
        Code::SUCCESS,
        "{}",
        response.error_code.message
    );
}

/// Whether `trajectory` comes to rest at the planned joints `q` between its ends.
fn rests_at(trajectory: &RobotTrajectory, q: &[f64]) -> bool {
    let points = &trajectory.joint_trajectory.points;
    points[1..points.len() - 1].iter().any(|p| {
        p.velocities.iter().all(|v| v.abs() < 1e-6)
            && p.positions.iter().zip(q).all(|(a, b)| (a - b).abs() < 1e-3)
    })
}

fn ends(trajectory: &RobotTrajectory) -> f64 {
    seconds(
        &trajectory
            .joint_trajectory
            .points
            .last()
            .unwrap()
            .time_from_start,
    )
}

/// A sweep across the front, each motion carrying on roughly where the one before was going.
const SWEEP: [[f64; 7]; 4] = [
    [-1.2, -0.6, 0.0, -2.2, 0.0, 1.6, 0.8],
    [-0.4, -0.3, 0.1, -1.9, 0.1, 1.7, 0.7],
    [0.4, -0.2, 0.2, -1.8, 0.2, 1.8, 0.6],
    [1.2, -0.4, 0.3, -2.0, 0.3, 1.9, 0.5],
];

#[test]
fn sequences_pass_their_joins_without_stopping_within_their_radii() {
    // Through the sweep's waypoints, each item slowed by its speed, joined within `radius`.
    let sweep = |radius: f64, speeds: [f64; 3]| {
        let items = (1..4)
            .map(|k| {
                let mut r = request("panda_arm", vec![joint_goal(&ARM, &SWEEP[k])]);
                (
                    r.max_velocity_scaling_factor,
                    r.max_acceleration_scaling_factor,
                ) = (speeds[k - 1], speeds[k - 1].powi(2));
                (r, if k < 3 { radius } else { 0.0 })
            })
            .collect();
        let response = sequence(items, &scene(vec![]), &SWEEP[0]);
        sequenced(&response);
        assert_eq!(
            response.planned_trajectories.len(),
            1,
            "one group, one trajectory"
        );
        response.planned_trajectories[0].clone()
    };
    let stopping = sweep(0.0, [1.0; 3]);
    assert!(rests_at(&stopping, &SWEEP[1]) && rests_at(&stopping, &SWEEP[2]));
    let joined = sweep(0.05, [1.0; 3]);
    assert!(!rests_at(&joined, &SWEEP[1]) && !rests_at(&joined, &SWEEP[2]));
    let points = &joined.joint_trajectory.points;
    let interior = &points[1..points.len() - 1];
    assert!(
        interior
            .iter()
            .all(|p| p.velocities.iter().any(|v| v.abs() > 1e-6)),
        "the joined sweep stops on the way"
    );
    let last = &points.last().unwrap().positions;
    assert!(
        last.iter()
            .zip(&SWEEP[3])
            .all(|(a, b)| (a - b).abs() < 1e-4)
    );
    assert!(
        ends(&joined) < 0.95 * ends(&stopping),
        "{} s joined, {} s stopping",
        ends(&joined),
        ends(&stopping)
    );
    // The hand passes each waypoint within the radius.
    let path = hand_path(&joined, &SWEEP[0]);
    for waypoint in &SWEEP[1..3] {
        let at = PLANNER.robot().ee_pose(&full(waypoint), Hand(0)).position;
        let nearest = path
            .iter()
            .map(|&(_, p)| p.distance(at))
            .fold(f32::INFINITY, f32::min);
        assert!(
            nearest < 0.05,
            "the hand passes {nearest} m from a waypoint"
        );
    }
    // Motions timed apart keep the stop between them.
    let slowed = sweep(0.05, [1.0, 0.5, 0.5]);
    assert!(rests_at(&slowed, &SWEEP[1]) && !rests_at(&slowed, &SWEEP[2]));
}

#[test]
fn each_item_starts_where_the_one_before_ends() {
    // To a pose, then 8 cm in along the hand's own z: a LIN goal in the hand's frame, which the
    // second item reads where the first leaves the hand.
    let start = PLANNER.robot().ee_pose(&full(&READY), Hand(0));
    let first = Pose::new(start.position + Vec3::new(0.1, -0.1, -0.1), start.rotation);
    let along = Pose::new(Vec3::new(0.0, 0.0, 0.08), Quat::IDENTITY);
    let items = |radius: f64| {
        vec![
            (
                request("panda_arm", vec![pose_goal("panda_link8", "world", first)]),
                radius,
            ),
            (
                MotionPlanRequest {
                    planner_id: "LIN".into(),
                    ..request(
                        "panda_arm",
                        vec![pose_goal("panda_link8", "panda_link8", along)],
                    )
                },
                0.0,
            ),
        ]
    };
    let inward = first.position + first.rotation * Vec3::Z * 0.08;
    for radius in [0.0, 0.03] {
        let response = sequence(items(radius), &scene(vec![]), &READY);
        sequenced(&response);
        assert_eq!(
            response.sequence_start.joint_state.name,
            PLANNER.robot().joint_names()
        );
        let path = hand_path(&response.planned_trajectories[0], &READY);
        let end = path.last().unwrap().1;
        assert!(
            end.distance(inward) < 2e-3,
            "radius {radius}: the hand ends {} m from 8 cm in",
            end.distance(inward)
        );
    }
}

#[test]
fn a_sequence_returns_a_trajectory_per_run_of_one_group() {
    let arm = |q: &[f64]| (request("panda_arm", vec![joint_goal(&ARM, q)]), 0.05);
    let fingers = (
        request("hand", vec![joint_goal(&["panda_finger_joint1"], &[0.035])]),
        0.05,
    );
    let mut back = arm(&SWEEP[1]);
    back.1 = 0.0;
    let response = sequence(
        vec![arm(&SWEEP[2]), fingers, arm(&SWEEP[3]), back],
        &scene(vec![]),
        &SWEEP[1],
    );
    sequenced(&response);
    let names: Vec<&[String]> = response
        .planned_trajectories
        .iter()
        .map(|t| t.joint_trajectory.joint_names.as_slice())
        .collect();
    assert_eq!(names, [&ARM[..], &["panda_finger_joint1"], &ARM[..]]);
    // Each run starts where the one before ends: the last arm run where the first left the arm.
    let points = |k: usize| &response.planned_trajectories[k].joint_trajectory.points;
    let (first, hand, last) = (points(0), points(1), points(2));
    assert_eq!(first.last().unwrap().positions, last[0].positions);
    assert!((hand.last().unwrap().positions[0] - 0.035).abs() < 1e-5);
    let end = &last.last().unwrap().positions;
    assert!(end.iter().zip(&SWEEP[1]).all(|(a, b)| (a - b).abs() < 1e-4));
}

#[test]
fn sequences_are_refused_as_pilz_refuses_them() {
    let to = |q: &[f64], radius: f64| (request("panda_arm", vec![joint_goal(&ARM, q)]), radius);
    let refusal = |items: Vec<(MotionPlanRequest, f64)>| {
        let response = sequence(items, &scene(vec![]), &READY);
        (response.error_code.val, response.error_code.message)
    };
    let empty = sequence(vec![], &scene(vec![]), &READY);
    assert_eq!(empty.error_code.val, Code::SUCCESS);
    assert!(empty.planned_trajectories.is_empty());
    assert_eq!(
        refusal(vec![to(&SWEEP[1], -0.01), to(&SWEEP[2], 0.0)]).0,
        Code::INVALID_MOTION_PLAN
    );
    assert_eq!(
        refusal(vec![to(&SWEEP[1], 0.05), to(&SWEEP[2], 0.05)]).0,
        Code::INVALID_MOTION_PLAN,
        "the last radius is not 0"
    );
    let mut restarted = to(&SWEEP[2], 0.0);
    restarted.0.start_state.joint_state = current(&READY);
    assert_eq!(
        refusal(vec![to(&SWEEP[1], 0.05), restarted]).0,
        Code::INVALID_ROBOT_STATE
    );
    let beyond = [3.5, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785];
    let (code, message) = refusal(vec![to(&SWEEP[1], 0.05), to(&beyond, 0.0)]);
    assert_eq!(code, Code::INVALID_GOAL_CONSTRAINTS);
    assert!(message.starts_with("item 1: "), "{message}");
    // Every item's group is checked before the scene: here the start is in collision too.
    let mut legs = to(&SWEEP[2], 0.0);
    legs.0.group_name = "legs".into();
    let items = vec![to(&SWEEP[1], 0.05), legs];
    let response = sequence(items, &scene(vec![on_the_fingers()]), &READY);
    assert_eq!(response.error_code.val, Code::INVALID_GROUP_NAME);
    assert!(
        response.error_code.message.starts_with("item 1: "),
        "{}",
        response.error_code.message
    );
}

#[test]
fn planner_settings_inherit_override_replace_and_reject_invalid_updates_atomically() {
    let planner = panda(SRDF);
    let defaults = planner.planner_settings("panda_arm", "batchplan").unwrap();
    planner
        .set_planner_parameters("", "batchplan", &update(&[("trajectory_dt", "0.1")]), false)
        .unwrap();
    let inherited = planner.planner_settings("panda_arm", "batchplan").unwrap();
    assert_eq!(inherited.trajectory_dt, 0.1);
    planner
        .set_planner_parameters("panda_arm", "", &update(&[("ik.seeds", "12")]), false)
        .unwrap();
    let overridden = planner.planner_settings("panda_arm", "batchplan").unwrap();
    assert_eq!(overridden.trajectory_dt, 0.1);
    assert_eq!(overridden.search.ik.seeds, 12);
    assert!(
        planner
            .set_planner_parameters(
                "panda_arm",
                "batchplan",
                &update(&[("trajectory_dt", "0.2"), ("ik.seeds", "0")]),
                false
            )
            .is_err()
    );
    assert_eq!(
        planner
            .planner_settings("panda_arm", "batchplan")
            .unwrap()
            .parameters(),
        overridden.parameters()
    );
    // The node refuses its own settings, and batchplan each solver's options.
    for (key, value) in [
        ("trajectory_dt", "0"),
        ("default_planning_time", "inf"),
        ("ik.max_step", "NaN"),
        ("planning.clearance", "-1"),
        ("cartesian.step", "0.000001"),
    ] {
        let refused = planner.set_planner_parameters(
            "panda_arm",
            "batchplan",
            &update(&[(key, value)]),
            false,
        );
        assert!(refused.is_err(), "{key}={value} was accepted");
    }
    planner
        .set_planner_parameters("panda_arm", "batchplan", &update(&[]), true)
        .unwrap();
    assert_eq!(
        planner
            .planner_settings("panda_arm", "batchplan")
            .unwrap()
            .parameters(),
        defaults.parameters()
    );
    assert!(planner.planner_settings("missing", "batchplan").is_err());
    assert!(planner.planner_settings("panda_arm", "missing").is_err());
}

/// A workcell URDF's fixed links are obstacles to every request, with or without a scene, and
/// the robot may rest on the one it is mounted on: the first moving link reaches 3 cm into the
/// base's mesh, which would refuse every start, IK solution and Cartesian path.
#[test]
fn a_workcells_fixed_links_are_obstacles_to_plans_ik_and_cartesian_paths() {
    let (center, size) = WALL;
    let start = [-1.0, 0.3, 0.0, -1.8, 0.0, 2.1, 0.785];
    let goal = [1.0, 0.3, 0.0, -1.8, 0.0, 2.1, 0.785];
    let meshes = MeshModel::try_new(CELL.robot()).unwrap();
    // The wall where the cell's URDF puts it.
    let at = CELL.robot().link_pose(&full(&start), "wall").unwrap();
    assert!((at.position - Vec3::from_array(center.map(|v| v as f32))).length() > 0.1);
    let half_extents = Vec3::from_array(size.map(|v| 0.5 * v as f32));
    let wall = World::new(vec![Obstacle::new(Shape::Cuboid { half_extents }, at)]);
    let clear = |q: &[f32]| {
        meshes
            .clearance(std::slice::from_ref(&wall), &[WorldId(0)], q)
            .unwrap()[0]
            .world
    };

    // A plan: around the wall, from a start that rests on the base.
    let asked = request("panda_arm", vec![joint_goal(&ARM, &goal)]);
    let answer = CELL.plan(&asked, &scene(vec![]), Some(&current(&start)));
    succeeded(&answer);
    for k in 0..answer.trajectory.joint_trajectory.points.len() {
        let q = waypoint(&answer, k, &full(&start));
        assert!(clear(&q) > 0.0, "waypoint {k} touches the wall");
    }
    // A request's allowed collision matrix has the last word on what rests on what.
    let mut apart = scene(vec![]);
    apart.allowed_collision_matrix = allowing("panda_link0", &["panda_link1"], false);
    let refused = CELL.plan(&asked, &apart, Some(&current(&start)));
    assert_eq!(
        refused.error_code.val,
        Code::START_STATE_IN_COLLISION,
        "{}",
        refused.error_code.message
    );
    // The scene's objects add to the URDF's, and cannot take a link's name to replace it.
    let renamed = scene(vec![cuboid("wall", "world", [0.0, 0.0, 2.0], [0.1; 3])]);
    let refused = CELL.plan(&asked, &renamed, Some(&current(&start)));
    assert_eq!(refused.error_code.val, Code::INVALID_OBJECT_NAME);

    // IK: a pose that puts the hand in the wall has no solution, and has one without the wall.
    let down = PLANNER.robot().ee_pose(&full(&READY), Hand(0)).rotation;
    let inside = Pose::new(Vec3::new(0.55, 0.0, 0.35), down);
    let mut ik = PositionIKRequest {
        group_name: "panda_arm".into(),
        ik_link_name: "panda_link8".into(),
        ..Default::default()
    };
    // The arm's base is the planning frame without the cell, and a link's frame within it.
    ik.pose_stamped.header.frame_id = "world".into();
    ik.pose_stamped.pose = pose_msg(inside);
    let (_, without) = PLANNER.ik(&ik, Some(&current(&READY)));
    assert_eq!(without.val, Code::SUCCESS, "{}", without.message);
    ik.pose_stamped.header.frame_id = "panda_link0".into();
    let (_, with) = CELL.ik(&ik, Some(&current(&READY)));
    assert_eq!(with.val, Code::NO_IK_SOLUTION, "{}", with.message);
    ik.pose_stamped.pose = pose_msg(Pose::new(Vec3::new(0.3, 0.3, 0.4), down));
    let (_, clear) = CELL.ik(&ik, Some(&current(&READY)));
    assert_eq!(clear.val, Code::SUCCESS, "{}", clear.message);

    // A Cartesian path: a straight line through the wall stops at it.
    let from = PLANNER.robot().ee_pose(&full(&READY), Hand(0));
    let beyond = Pose::new(Vec3::new(0.7, 0.0, 0.35), from.rotation);
    let mut line = GetCartesianPath_Request {
        group_name: "panda_arm".into(),
        link_name: "panda_link8".into(),
        waypoints: vec![pose_msg(beyond)],
        ..Default::default()
    };
    line.header.frame_id = "world".into();
    let free = PLANNER.cartesian_path(&line, Some(&current(&READY)));
    assert_eq!(free.fraction, 1.0, "{}", free.error_code.message);
    line.header.frame_id = "panda_link0".into();
    let stopped = CELL.cartesian_path(&line, Some(&current(&READY)));
    assert!(
        stopped.fraction > 0.0 && stopped.fraction < 1.0,
        "fraction {}: {}",
        stopped.fraction,
        stopped.error_code.message
    );
    line.waypoints = vec![pose_msg(Pose::new(Vec3::new(0.3, 0.3, 0.4), from.rotation))];
    let beside = CELL.cartesian_path(&line, Some(&current(&READY)));
    assert_eq!(beside.fraction, 1.0, "{}", beside.error_code.message);
}

/// Requests may name any planner, as MoveIt's and Pilz's clients do: all but `LIN` plan as
/// `batchplan` does.
#[test]
fn any_planner_but_lin_plans_as_batchplan() {
    for planner in ["PTP", "RRTConnectkConfigDefault"] {
        let asked = MotionPlanRequest {
            planner_id: planner.into(),
            ..request(
                "panda_arm",
                vec![joint_goal(&ARM, &[0.6, -0.4, 0.2, -2.0, 0.1, 1.8, 0.6])],
            )
        };
        succeeded(&plan(&asked, &scene(vec![]), &READY));
    }
}

fn update(pairs: &[(&str, &str)]) -> std::collections::BTreeMap<String, String> {
    pairs
        .iter()
        .map(|(k, v)| (k.to_string(), v.to_string()))
        .collect()
}

/// A group's settings are what its plans, IK and Cartesian paths run with, and no other group's.
#[test]
fn a_groups_settings_change_its_requests_and_no_other_groups() {
    let planner = panda(SRDF);
    let sampling = |trajectory: &RobotTrajectory| {
        let points = &trajectory.joint_trajectory.points;
        let largest_gap = points
            .windows(2)
            .map(|w| seconds(&w[1].time_from_start) - seconds(&w[0].time_from_start))
            .fold(0.0, f64::max);
        (largest_gap, points.len())
    };
    let goal = [0.6, -0.4, 0.2, -2.0, 0.1, 1.8, 0.6];
    let plan = |group: &str| {
        // The group with the hand moves a finger too.
        let (mut names, mut values) = (ARM.to_vec(), goal.to_vec());
        if group == "panda_arm_hand" {
            names.push("panda_finger_joint1");
            values.push(0.02);
        }
        let asked = request(group, vec![joint_goal(&names, &values)]);
        let answer = planner.plan(&asked, &scene(vec![]), Some(&current(&READY)));
        succeeded(&answer);
        sampling(&answer.trajectory)
    };
    let target = planner.robot().ee_pose(&full(&goal), Hand(0));
    let ik = |group: &str| {
        let mut ik = PositionIKRequest {
            group_name: group.into(),
            ik_link_name: "panda_link8".into(),
            ..Default::default()
        };
        ik.pose_stamped.header.frame_id = "world".into();
        ik.pose_stamped.pose = pose_msg(target);
        planner.ik(&ik, Some(&current(&READY))).1.val
    };
    let line = |group: &str| {
        let mut asked = GetCartesianPath_Request {
            group_name: group.into(),
            link_name: "panda_link8".into(),
            waypoints: vec![pose_msg(target)],
            ..Default::default()
        };
        asked.header.frame_id = "world".into();
        let answer = planner.cartesian_path(&asked, Some(&current(&READY)));
        assert_eq!(answer.fraction, 1.0, "{}", answer.error_code.message);
        sampling(&answer.solution)
    };
    let arm_default = plan("panda_arm");
    let hand_default = plan("panda_arm_hand");
    let arm_line_default = line("panda_arm");
    let hand_line_default = line("panda_arm_hand");
    assert!(arm_default.0 <= 0.02 + 1e-6, "{arm_default:?}");
    assert_eq!(ik("panda_arm"), Code::SUCCESS);

    // Waypoints five times as far apart, and an IK that cannot get anywhere.
    let slow = update(&[
        ("trajectory_dt", "0.1"),
        ("ik.seeds", "1"),
        ("ik.iterations", "1"),
    ]);
    planner
        .set_planner_parameters("panda_arm", "batchplan", &slow, false)
        .unwrap();
    let arm_coarse = plan("panda_arm");
    let arm_line_coarse = line("panda_arm");
    assert!(arm_coarse.0 <= 0.1 + 1e-6, "{arm_coarse:?}");
    assert!(arm_line_coarse.0 <= 0.1 + 1e-6, "{arm_line_coarse:?}");
    assert!(
        arm_coarse.1 < arm_default.1,
        "{arm_coarse:?} vs {arm_default:?}"
    );
    assert!(
        arm_line_coarse.1 < arm_line_default.1,
        "{arm_line_coarse:?} vs {arm_line_default:?}"
    );
    assert_eq!(ik("panda_arm"), Code::NO_IK_SOLUTION);
    assert_eq!(plan("panda_arm_hand"), hand_default);
    assert_eq!(line("panda_arm_hand"), hand_line_default);
    assert_eq!(ik("panda_arm_hand"), Code::SUCCESS);
}

/// Each planning attempt searches from seeds of its own: where one attempt's luck decides, more
/// attempts succeed more often.
#[test]
fn planning_attempts_search_from_different_seeds() {
    let planner = panda(SRDF);
    // The ceiling limits how far the arm can lift to get around the wall.
    let obstacles = scene(vec![
        cuboid("wall", "world", [0.3, 0.0, 0.6], [0.1, 1.2, 1.2]),
        cuboid("ceiling", "world", [0.0, 0.0, 1.05], [1.8, 1.8, 0.1]),
    ]);
    let start = [-1.45, 0.3, 0.0, -1.8, 0.0, 2.1, 0.785];
    let goal = [1.45, 0.3, 0.0, -1.8, 0.0, 2.1, 0.785];
    let solved = |attempts: i32| {
        (0..24)
            .filter(|seed| {
                let unlucky = update(&[
                    ("planning.max_samples", "256"),
                    ("planning.rng_seed", &seed.to_string()),
                ]);
                planner
                    .set_planner_parameters("panda_arm", "batchplan", &unlucky, true)
                    .unwrap();
                let asked = MotionPlanRequest {
                    num_planning_attempts: attempts,
                    ..request("panda_arm", vec![joint_goal(&ARM, &goal)])
                };
                let answer = planner.plan(&asked, &obstacles, Some(&current(&start)));
                answer.error_code.val == Code::SUCCESS
            })
            .count()
    };
    let (once, often) = (solved(1), solved(8));
    assert!(
        (1..24).contains(&once),
        "one attempt solved {once} of 24: its luck no longer decides, so retries show nothing"
    );
    assert!(
        often > once,
        "eight attempts solved {often} of 24, one attempt {once}"
    );
}
