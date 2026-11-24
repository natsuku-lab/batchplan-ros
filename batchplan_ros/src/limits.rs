//! MoveIt's `joint_limits.yaml` as batchplan joint limits.

use std::collections::{BTreeMap, BTreeSet, HashMap};

use anyhow::{Context, Result, bail};
use batchplan::JointLimits;
use rclrs::{DeclarationError, Node, ParameterValue, ReadOnlyParameter};
use serde::{Deserialize, de::IgnoredAny};

use crate::srdf::Tree;

const PREFIX: &str = "joint_limits.";

#[derive(Default, Deserialize)]
struct File {
    #[serde(default)]
    joint_limits: HashMap<String, Entry>,
}

#[derive(Default, Deserialize)]
#[serde(default)]
struct Entry {
    has_position_limits: bool,
    min_position: Option<f64>,
    max_position: Option<f64>,
    has_velocity_limits: bool,
    max_velocity: Option<f64>,
    has_acceleration_limits: bool,
    max_acceleration: Option<f64>,
    has_jerk_limits: bool,
    max_jerk: Option<f64>,
}

impl Entry {
    fn apply_parameter(&mut self, field: &str, value: ParameterValue) -> Result<()> {
        match field {
            "has_position_limits" => self.has_position_limits = bool::try_from(value)?,
            "has_velocity_limits" => self.has_velocity_limits = bool::try_from(value)?,
            "has_acceleration_limits" => self.has_acceleration_limits = bool::try_from(value)?,
            "has_jerk_limits" => self.has_jerk_limits = bool::try_from(value)?,
            field => {
                let number = match value {
                    ParameterValue::Double(number) => number,
                    ParameterValue::Integer(number) => number as f64,
                    _ => bail!("expected a numeric limit"),
                };
                let slot = match field {
                    "min_position" => &mut self.min_position,
                    "max_position" => &mut self.max_position,
                    "max_velocity" => &mut self.max_velocity,
                    "max_acceleration" => &mut self.max_acceleration,
                    "max_jerk" => &mut self.max_jerk,
                    _ => unreachable!("only supported limit parameters are declared"),
                };
                *slot = Some(number);
            }
        }
        Ok(())
    }
}

impl From<Entry> for JointLimits {
    fn from(entry: Entry) -> Self {
        let enabled = |flag: bool, value: Option<f64>| {
            value
                .filter(|&value| flag && value > 0.0)
                .map(|value| value as f32)
        };
        let position = match (
            entry.has_position_limits,
            entry.min_position,
            entry.max_position,
        ) {
            (true, Some(lo), Some(hi)) => Some([lo as f32, hi as f32]),
            _ => None,
        };
        Self {
            position,
            velocity: enabled(entry.has_velocity_limits, entry.max_velocity),
            acceleration: enabled(entry.has_acceleration_limits, entry.max_acceleration),
            jerk: enabled(entry.has_jerk_limits, entry.max_jerk),
        }
    }
}

impl File {
    fn parse(text: &str) -> Result<Self> {
        serde_saphyr::from_str(text).context("parsing joint_limits.yaml")
    }

    fn into_limits(self) -> HashMap<String, JointLimits> {
        self.joint_limits
            .into_iter()
            .map(|(name, entry)| (name, entry.into()))
            .collect()
    }
}

/// Each joint's limits that the file enables (`has_*_limits: true`).
pub fn parse(text: &str) -> Result<HashMap<String, JointLimits>> {
    Ok(File::parse(text)?.into_limits())
}

pub(crate) fn for_robot(
    tree: &Tree,
    configured: &HashMap<String, JointLimits>,
) -> HashMap<String, JointLimits> {
    configured
        .iter()
        .filter_map(|(name, limits)| {
            if tree.has_limit_joint(name) {
                Some((name.clone(), *limits))
            } else {
                rclrs::log_warn!(
                    "batchplan_planner",
                    "ignoring joint_limits for unknown joint '{name}'"
                );
                None
            }
        })
        .collect()
}

/// Startup joint limits and the declarations that keep them visible as read-only ROS parameters.
#[derive(Debug)]
pub struct JointLimitParameters {
    /// Effective limits after applying inline ROS overrides to the optional limits file.
    pub limits: HashMap<String, JointLimits>,
    _parameters: Vec<ReadOnlyParameter<ParameterValue>>,
}

impl JointLimitParameters {
    /// Uses the same startup arguments passed to the ROS context to discover inline joint limits.
    pub fn from_node(node: &Node, limits_file: &str, args: &[String]) -> Result<Self> {
        let mut file = if limits_file.is_empty() {
            File::default()
        } else {
            let yaml = std::fs::read_to_string(limits_file)
                .with_context(|| format!("reading {limits_file}"))?;
            File::parse(&yaml).with_context(|| format!("loading {limits_file}"))?
        };
        let mut parameters = Vec::new();
        for name in parameter_names(args)? {
            let Some((joint, field)) = limit_parameter(&name) else {
                continue;
            };
            let parameter = match node
                .declare_parameter::<ParameterValue>(name.as_str())
                .read_only()
            {
                Ok(parameter) => parameter,
                Err(DeclarationError::NoValueAvailable) => continue,
                Err(error) => return Err(error).with_context(|| format!("declaring {name}")),
            };
            file.joint_limits
                .entry(joint.to_owned())
                .or_default()
                .apply_parameter(field, parameter.get())
                .with_context(|| format!("reading {name}"))?;
            parameters.push(parameter);
        }
        Ok(Self {
            limits: file.into_limits(),
            _parameters: parameters,
        })
    }
}

fn limit_parameter(name: &str) -> Option<(&str, &str)> {
    let (joint, field) = name.strip_prefix(PREFIX)?.rsplit_once('.')?;
    (!joint.is_empty()
        && matches!(
            field,
            "has_position_limits"
                | "min_position"
                | "max_position"
                | "has_velocity_limits"
                | "max_velocity"
                | "has_acceleration_limits"
                | "max_acceleration"
                | "has_jerk_limits"
                | "max_jerk"
        ))
    .then_some((joint, field))
}

// rclrs resolves overrides when a parameter is declared but does not enumerate their names.
// Discover candidates from the startup inputs and let rclrs resolve their values and node scope.
fn parameter_names(args: &[String]) -> Result<BTreeSet<String>> {
    let mut names = BTreeSet::new();
    let mut in_ros_args = false;
    let mut args = args.iter().skip(1).map(String::as_str);
    while let Some(arg) = args.next() {
        match arg {
            "--ros-args" => in_ros_args = true,
            "--" => in_ros_args = false,
            "--params-file" if in_ros_args => {
                if let Some(path) = args.next() {
                    let candidates = std::fs::read_to_string(path)
                        .with_context(|| format!("reading ROS parameter file {path}"))?;
                    let file: ParameterTree = serde_saphyr::from_str(&candidates)
                        .with_context(|| format!("looking up limit parameters in {path}"))?;
                    file.collect_names(None, &mut names);
                }
            }
            "--param" | "-p" if in_ros_args => {
                if let Some((name, _)) = args.next().and_then(|arg| arg.split_once(":=")) {
                    let name = name.rsplit(':').next().unwrap_or(name);
                    if name.starts_with(PREFIX) {
                        names.insert(name.to_owned());
                    }
                }
            }
            _ => {}
        }
    }
    Ok(names)
}

#[derive(Deserialize)]
#[serde(untagged)]
enum ParameterTree {
    Map(BTreeMap<String, ParameterTree>),
    Other(IgnoredAny),
}

impl ParameterTree {
    fn collect_names(&self, prefix: Option<&str>, names: &mut BTreeSet<String>) {
        match (self, prefix) {
            (Self::Map(entries), None) => {
                for (name, child) in entries {
                    child.collect_names((name == "ros__parameters").then_some(""), names);
                }
            }
            (Self::Map(entries), Some(prefix)) => {
                for (name, child) in entries {
                    let name = format!("{prefix}{name}");
                    if name == "joint_limits" || name.starts_with(PREFIX) {
                        child.collect_names(Some(&format!("{name}.")), names);
                    }
                }
            }
            (Self::Other(_), Some(prefix)) if prefix.starts_with(PREFIX) => {
                names.insert(prefix.trim_end_matches('.').to_owned());
            }
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{ParameterTree, limit_parameter};

    #[test]
    fn discovers_nested_and_dotted_joint_limit_parameters() {
        let file: ParameterTree = serde_saphyr::from_str(
            r#"
/**:
  ros__parameters:
    robot_description: |
      <robot name="test"/>
    controller_names: [one, two]
    joint_limits:
      robot/arm.slide:
        has_velocity_limits: true
        max_velocity: 2
namespace:
  planner:
    ros__parameters:
      joint_limits.arm.max_acceleration: 3.75
"#,
        )
        .unwrap();
        let mut names = Default::default();
        file.collect_names(None, &mut names);
        assert_eq!(
            names
                .iter()
                .filter_map(|name| limit_parameter(name))
                .collect::<Vec<_>>(),
            [
                ("arm", "max_acceleration"),
                ("robot/arm.slide", "has_velocity_limits"),
                ("robot/arm.slide", "max_velocity"),
            ],
        );
    }
}
