//! MoveIt YAML and ROS startup overrides as batchplan joint limits.

use std::borrow::Cow;
use std::collections::{BTreeMap, BTreeSet, HashMap};

use anyhow::{Context, Result, bail, ensure};
use batchplan::JointLimits;
use granit_parser::{Event, Parser};
use rclrs::{DeclarationError, Node, ParameterValue, ReadOnlyParameter};
use serde::Deserialize;

use crate::srdf::Tree;

const PREFIX: &str = "joint_limits.";

#[derive(Default, Deserialize)]
struct File {
    #[serde(default)]
    joint_limits: BTreeMap<String, Entry>,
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
    fn apply(&mut self, field: Field, value: ParameterValue) -> Result<()> {
        match field {
            Field::HasPositionLimits => self.has_position_limits = bool::try_from(value)?,
            Field::MinPosition => self.min_position = Some(number(value)?),
            Field::MaxPosition => self.max_position = Some(number(value)?),
            Field::HasVelocityLimits => self.has_velocity_limits = bool::try_from(value)?,
            Field::MaxVelocity => self.max_velocity = Some(number(value)?),
            Field::HasAccelerationLimits => self.has_acceleration_limits = bool::try_from(value)?,
            Field::MaxAcceleration => self.max_acceleration = Some(number(value)?),
            Field::HasJerkLimits => self.has_jerk_limits = bool::try_from(value)?,
            Field::MaxJerk => self.max_jerk = Some(number(value)?),
        }
        Ok(())
    }

    fn into_limits(self, joint: &str) -> Result<JointLimits> {
        let finite = |field: &str, value: Option<f64>| {
            let value = value.with_context(|| format!("{PREFIX}{joint}.{field} is required"))?;
            ensure!(
                (value as f32).is_finite(),
                "{PREFIX}{joint}.{field} must be finite and representable as f32, got {value}"
            );
            Ok(value)
        };
        let positive = |enabled: bool, field: &str, value| {
            if !enabled {
                return Ok(None);
            }
            let value = finite(field, value)? as f32;
            ensure!(
                value > 0.0,
                "{PREFIX}{joint}.{field} must be positive, got {value}"
            );
            Ok(Some(value))
        };
        let position = if self.has_position_limits {
            let lower = finite("min_position", self.min_position)?;
            let upper = finite("max_position", self.max_position)?;
            ensure!(
                lower <= upper,
                "{PREFIX}{joint}.min_position ({lower}) exceeds {PREFIX}{joint}.max_position ({upper})"
            );
            Some([lower as f32, upper as f32])
        } else {
            None
        };
        Ok(JointLimits {
            position,
            velocity: positive(self.has_velocity_limits, "max_velocity", self.max_velocity)?,
            acceleration: positive(
                self.has_acceleration_limits,
                "max_acceleration",
                self.max_acceleration,
            )?,
            jerk: positive(self.has_jerk_limits, "max_jerk", self.max_jerk)?,
            torque: None,
        })
    }
}

fn number(value: ParameterValue) -> Result<f64> {
    match value {
        ParameterValue::Double(number) => Ok(number),
        ParameterValue::Integer(number) => Ok(number as f64),
        _ => bail!("expected a numeric limit"),
    }
}

impl File {
    fn parse(text: &str) -> Result<Self> {
        serde_saphyr::from_str(text).context("parsing joint_limits.yaml")
    }

    fn into_limits(self) -> Result<HashMap<String, JointLimits>> {
        self.joint_limits
            .into_iter()
            .map(|(joint, entry)| {
                let limits = entry.into_limits(&joint)?;
                Ok((joint, limits))
            })
            .collect()
    }
}

/// Each joint's limits that the file enables (`has_*_limits: true`).
pub fn parse(text: &str) -> Result<HashMap<String, JointLimits>> {
    File::parse(text)?.into_limits()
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
    pub fn try_new(node: &Node, limits_file: &str, args: &[String]) -> Result<Self> {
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
                .apply(field, parameter.get())
                .with_context(|| format!("reading {name}"))?;
            parameters.push(parameter);
        }
        Ok(Self {
            limits: file.into_limits()?,
            _parameters: parameters,
        })
    }
}

enum Field {
    HasPositionLimits,
    MinPosition,
    MaxPosition,
    HasVelocityLimits,
    MaxVelocity,
    HasAccelerationLimits,
    MaxAcceleration,
    HasJerkLimits,
    MaxJerk,
}

fn limit_parameter(name: &str) -> Option<(&str, Field)> {
    let (joint, field) = name.strip_prefix(PREFIX)?.rsplit_once('.')?;
    let field = match field {
        "has_position_limits" => Field::HasPositionLimits,
        "min_position" => Field::MinPosition,
        "max_position" => Field::MaxPosition,
        "has_velocity_limits" => Field::HasVelocityLimits,
        "max_velocity" => Field::MaxVelocity,
        "has_acceleration_limits" => Field::HasAccelerationLimits,
        "max_acceleration" => Field::MaxAcceleration,
        "has_jerk_limits" => Field::HasJerkLimits,
        "max_jerk" => Field::MaxJerk,
        _ => return None,
    };
    (!joint.is_empty()).then_some((joint, field))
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
                    collect_names(&candidates, &mut names)
                        .with_context(|| format!("looking up limit parameters in {path}"))?;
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

enum Scope {
    Nodes,
    Parameters(String),
    Ignored,
}

impl Scope {
    fn mapping(&self, name: &str) -> Self {
        match self {
            Self::Nodes if name == "ros__parameters" => Self::Parameters(String::new()),
            Self::Nodes => Self::Nodes,
            Self::Parameters(prefix) => {
                let name = format!("{prefix}{name}");
                if name == "joint_limits" || name.starts_with(PREFIX) {
                    Self::Parameters(format!("{name}."))
                } else {
                    Self::Ignored
                }
            }
            Self::Ignored => Self::Ignored,
        }
    }

    fn collect(&self, name: &str, names: &mut BTreeSet<String>) {
        if let Self::Parameters(prefix) = self {
            let name = format!("{prefix}{name}");
            if name.starts_with(PREFIX) {
                names.insert(name);
            }
        }
    }
}

struct Mapping<'a> {
    scope: Scope,
    key: Option<Cow<'a, str>>,
}

// A YAML mapping can repeat a ROS node scope. Visit each occurrence so that declaration can
// recover every limit that ROS parsed, including keys from earlier occurrences of that scope.
fn collect_names(yaml: &str, names: &mut BTreeSet<String>) -> Result<()> {
    let mut mappings: Vec<Option<Mapping<'_>>> = Vec::new();
    let events = Parser::new_from_str(yaml);
    for event in events {
        let current = mappings.last_mut();
        match event?.0 {
            Event::MappingStart(..) => {
                let scope = match current {
                    None => Scope::Nodes,
                    Some(Some(mapping)) => mapping
                        .scope
                        .mapping(mapping.key.take().as_deref().unwrap_or_default()),
                    Some(None) => Scope::Ignored,
                };
                mappings.push(Some(Mapping { scope, key: None }));
            }
            Event::Scalar(value, ..) => {
                if let Some(Some(mapping)) = current {
                    match mapping.key.take() {
                        Some(key) => mapping.scope.collect(&key, names),
                        None => mapping.key = Some(value),
                    }
                }
            }
            Event::SequenceStart(..) => {
                if let Some(Some(mapping)) = current
                    && let Some(key) = mapping.key.take()
                {
                    mapping.scope.collect(&key, names);
                }
                mappings.push(None);
            }
            Event::MappingEnd | Event::SequenceEnd => {
                mappings.pop();
            }
            _ => {}
        }
    }
    Ok(())
}
