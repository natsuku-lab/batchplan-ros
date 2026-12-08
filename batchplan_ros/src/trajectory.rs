//! Sampled batchplan trajectories as ROS trajectories.

use batchplan::{JointTrajectory, Robot};
use ros_env::builtin_interfaces::msg::Duration;
use ros_env::moveit_msgs::msg::RobotTrajectory;
use ros_env::trajectory_msgs::msg::JointTrajectoryPoint;

/// Joint samples with their individual times, for trajectories sampled by joint displacement.
#[derive(Clone)]
pub struct Samples {
    pub dof: usize,
    duration: f32,
    times: Vec<f32>,
    pub positions: Vec<f32>,
    velocities: Vec<f32>,
    accelerations: Vec<f32>,
}

impl Samples {
    pub fn from_uniform(trajectory: &JointTrajectory) -> Self {
        let count = trajectory.positions.len() / trajectory.dof;
        Self {
            dof: trajectory.dof,
            duration: trajectory.duration,
            times: (0..count)
                .map(|k| (k as f32 * trajectory.dt).min(trajectory.duration))
                .collect(),
            positions: trajectory.positions.clone(),
            velocities: trajectory.velocities.clone(),
            accelerations: trajectory.accelerations.clone(),
        }
    }

    pub fn with_start(
        dof: usize,
        duration: f32,
        position: &[f32],
        velocity: &[f32],
        acceleration: &[f32],
    ) -> Self {
        Self {
            dof,
            duration,
            times: vec![0.0],
            positions: position.to_vec(),
            velocities: velocity.to_vec(),
            accelerations: acceleration.to_vec(),
        }
    }

    pub fn push(&mut self, time: f32, position: &[f32], velocity: &[f32], acceleration: &[f32]) {
        self.times.push(time);
        self.positions.extend_from_slice(position);
        self.velocities.extend_from_slice(velocity);
        self.accelerations.extend_from_slice(acceleration);
    }
}

/// The trajectory of `joints` through `pieces` one after another, each starting at rest where the
/// one before ends. Each piece carries its sample times, and the first point of each later piece
/// is left out because it duplicates the preceding endpoint.
pub fn robot_trajectory(pieces: &[Samples], robot: &Robot, joints: &[usize]) -> RobotTrajectory {
    let mut out = RobotTrajectory::default();
    out.joint_trajectory.joint_names = joints
        .iter()
        .map(|&j| robot.joint_names()[j].clone())
        .collect();
    let mut begins = 0.0;
    for (i, piece) in pieces.iter().enumerate() {
        let column = |values: &[f32], k: usize| {
            joints
                .iter()
                .map(|&j| f64::from(values[k * piece.dof + j]))
                .collect()
        };
        let samples = piece.positions.len() / piece.dof;
        let points = (usize::from(i > 0)..samples).map(|k| JointTrajectoryPoint {
            positions: column(&piece.positions, k),
            velocities: column(&piece.velocities, k),
            accelerations: column(&piece.accelerations, k),
            effort: vec![],
            time_from_start: duration(begins + piece.times[k]),
        });
        out.joint_trajectory.points.extend(points);
        begins += piece.duration;
    }
    out
}

pub fn duration(seconds: f32) -> Duration {
    let nanos = (f64::from(seconds) * 1e9).round() as i64;
    Duration {
        sec: (nanos / 1_000_000_000) as i32,
        nanosec: (nanos % 1_000_000_000) as u32,
    }
}
