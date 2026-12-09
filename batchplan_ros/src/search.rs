//! Search settings shared by motion planning, IK and Cartesian paths.

use std::collections::BTreeMap;

use anyhow::{Result, ensure};
use batchplan::{IkOptions, PlanOptions, ToolPathOptions};

macro_rules! search_fields {
    ($float:ident, $integer:ident, $options:ident) => {
        $float!("default_planning_time", $options.default_planning_time);
        $integer!("solutions_per_pose", $options.solutions_per_pose);
        $float!("solution_distance", $options.solution_distance);
        $integer!("ik.seeds", $options.ik.seeds);
        $integer!("ik.iterations", $options.ik.iterations);
        $integer!("ik.rng_seed", $options.ik.rng_seed);
        $float!("ik.max_step", $options.ik.max_step);
        $float!("ik.position_tolerance", $options.ik.position_tolerance);
        $float!("ik.rotation_tolerance", $options.ik.rotation_tolerance);
        $integer!("planning.seeds", $options.planning.seeds);
        $integer!("planning.control_points", $options.planning.control_points);
        $integer!("planning.max_samples", $options.planning.max_samples);
        $integer!("planning.rng_seed", $options.planning.rng_seed);
        $float!("planning.clearance", $options.planning.clearance);
        $float!("cartesian.step", $options.cartesian.step);
        $float!("cartesian.precision", $options.cartesian.precision);
        $float!(
            "cartesian.rotation_precision",
            $options.cartesian.rotation_precision
        );
    };
}

/// A request's immutable settings, selected by its MoveIt planner configuration.
#[derive(Clone, Debug)]
pub struct PlannerSettings {
    /// Native search options used by this configuration.
    pub search: SearchOptions,
    /// Reference time between waypoints and mesh checks at full speed; zero disables this limit.
    pub trajectory_dt: f32,
    /// Maximum per-joint displacement between waypoints and mesh checks; zero disables this limit.
    pub trajectory_ds: f32,
}

/// The ROS parameter type that carries a setting.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// A `double`.
    Float,
    /// An `integer`.
    Integer,
}

impl PlannerSettings {
    /// Every setting's name, as in [`Self::parameters`], and the ROS parameter type for it.
    #[must_use]
    pub fn kinds() -> Vec<(&'static str, Kind)> {
        let mut kinds = vec![];
        macro_rules! float {
            ($name:literal, $value:expr) => {
                kinds.push(($name, Kind::Float));
            };
        }
        macro_rules! integer {
            ($name:literal, $value:expr) => {
                kinds.push(($name, Kind::Integer));
            };
        }
        search_fields!(float, integer, options);
        float!("trajectory_dt", trajectory_dt);
        float!("trajectory_ds", trajectory_ds);
        kinds
    }

    /// Every setting as text, by name: what MoveIt's planner-parameter services carry.
    #[must_use]
    pub fn parameters(&self) -> BTreeMap<String, String> {
        let mut values = BTreeMap::new();
        let options = &self.search;
        macro_rules! field {
            ($name:literal, $value:expr) => {
                values.insert($name.into(), $value.to_string());
            };
        }
        search_fields!(field, field, options);
        field!("trajectory_dt", self.trajectory_dt);
        field!("trajectory_ds", self.trajectory_ds);
        values
    }

    /// A copy with `values` applied, or the first one that names no setting or does not parse.
    /// Whether the values can be planned with is the planner's to say, which asks batchplan.
    pub fn with_parameters(&self, values: &BTreeMap<String, String>) -> Result<Self> {
        let mut result = self.clone();
        let options = &mut result.search;
        let mut remaining = values.clone();
        macro_rules! field {
            ($name:literal, $value:expr) => {
                if let Some(value) = remaining.remove($name) {
                    $value = value
                        .parse()
                        .map_err(|e| anyhow::anyhow!("{}: {e}", $name))?;
                }
            };
        }
        search_fields!(field, field, options);
        field!("trajectory_dt", result.trajectory_dt);
        field!("trajectory_ds", result.trajectory_ds);
        ensure!(
            remaining.is_empty(),
            "unknown planner parameters: {:?}",
            remaining.keys()
        );
        Ok(result)
    }

    /// Checks the node's settings and each solver's options before accepting an update.
    pub(crate) fn check(&self) -> Result<()> {
        let search = &self.search;
        ensure!(
            self.trajectory_dt.is_finite() && self.trajectory_dt >= 0.0,
            "trajectory_dt must be finite and nonnegative"
        );
        ensure!(
            self.trajectory_ds.is_finite() && self.trajectory_ds >= 0.0,
            "trajectory_ds must be finite and nonnegative"
        );
        ensure!(
            self.trajectory_dt > 0.0 || self.trajectory_ds > 0.0,
            "trajectory_dt and trajectory_ds cannot both be zero"
        );
        ensure!(
            search.solutions_per_pose > 0,
            "solutions_per_pose must be positive"
        );
        ensure!(
            search.solution_distance.is_finite() && search.solution_distance >= 0.0,
            "solution_distance must be finite and not negative"
        );
        ensure!(
            search.default_planning_time > 0.0
                && std::time::Duration::try_from_secs_f64(search.default_planning_time).is_ok(),
            "default_planning_time must be positive and representable as a duration"
        );
        search.ik.check()?;
        search.planning.check()?;
        search.cartesian.check()?;
        Ok(())
    }
}

/// Configurable BatchPlan searches; request time and attempts remain MoveIt controls.
#[derive(Clone, Debug)]
pub struct SearchOptions {
    /// Pose-goal and standalone IK searches.
    pub ik: IkOptions,
    /// Free-space path searches and optional trajectory optimization.
    pub planning: PlanOptions,
    /// Straight-line and Cartesian waypoint tracking.
    pub cartesian: ToolPathOptions,
    /// Maximum distinct IK configurations planned toward per pose goal.
    pub solutions_per_pose: usize,
    /// Minimum joint-space distance between retained IK configurations.
    pub solution_distance: f32,
    /// Time budget in seconds when a request gives none.
    pub default_planning_time: f64,
}

impl Default for SearchOptions {
    fn default() -> Self {
        Self {
            ik: IkOptions::default(),
            planning: PlanOptions::default(),
            cartesian: ToolPathOptions::default(),
            solutions_per_pose: 4,
            solution_distance: 0.05,
            default_planning_time: 5.0,
        }
    }
}

impl SearchOptions {
    /// Diversifies retries without changing the configured first attempt.
    #[must_use]
    pub fn for_attempt(&self, attempt: u64) -> Self {
        let mut options = self.clone();
        let offset = attempt.wrapping_mul(104_729);
        options.ik.rng_seed = options.ik.rng_seed.wrapping_add(offset);
        options.planning.rng_seed = options.planning.rng_seed.wrapping_add(offset);
        options
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parameters_round_trip_and_an_update_that_does_not_parse_changes_nothing() {
        let settings = PlannerSettings {
            search: SearchOptions::default(),
            trajectory_dt: 0.01,
            trajectory_ds: 0.0,
        };
        let original = settings.parameters();
        assert_eq!(
            settings.with_parameters(&original).unwrap().parameters(),
            original
        );
        for (key, value) in [
            ("ik.seeds", "-1"),
            ("ik.seeds", "many"),
            ("planning.max_samples", "1.5"),
            ("unknown", "1"),
        ] {
            let update = BTreeMap::from([
                ("solution_distance".into(), "0.2".into()),
                (key.into(), value.into()),
            ]);
            assert!(settings.with_parameters(&update).is_err(), "{key}");
        }
        let changed = settings
            .with_parameters(&BTreeMap::from([
                ("planning.clearance".into(), "0.03".into()),
                ("planning.max_samples".into(), "500".into()),
            ]))
            .unwrap();
        assert_eq!(changed.search.planning.clearance, 0.03);
        assert_eq!(changed.search.planning.max_samples, 500);
    }

    #[test]
    fn the_nodes_own_settings_are_checked() {
        let settings = PlannerSettings {
            search: SearchOptions::default(),
            trajectory_dt: 0.02,
            trajectory_ds: 0.0,
        };
        settings.check().unwrap();
        for (key, value) in [
            ("trajectory_dt", "inf"),
            ("trajectory_dt", "0"),
            ("solutions_per_pose", "0"),
            ("solution_distance", "NaN"),
            ("default_planning_time", "inf"),
            ("default_planning_time", "0"),
        ] {
            let update = BTreeMap::from([(key.into(), value.into())]);
            let changed = settings.with_parameters(&update).unwrap();
            assert!(changed.check().is_err(), "{key}={value}");
        }
    }

    #[test]
    fn a_retry_changes_every_seed_and_the_first_attempt_none() {
        let options = SearchOptions::default();
        let first = options.for_attempt(0);
        assert_eq!(first.ik.rng_seed, options.ik.rng_seed);
        assert_eq!(first.planning.rng_seed, options.planning.rng_seed);
        let second = options.for_attempt(1);
        assert_ne!(second.ik.rng_seed, options.ik.rng_seed);
        assert_ne!(second.planning.rng_seed, options.planning.rng_seed);
    }
}
