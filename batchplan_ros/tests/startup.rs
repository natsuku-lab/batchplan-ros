//! Startup limits and cached collision models through the node and planner interfaces.

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

use batchplan::JointLimits;
use batchplan_ros::{DeviceKind, JointLimitParameters, Planner, PlannerOptions};
use rclrs::{Context, CreateBasicExecutor, DeclarationError, InitOptions, ParameterValue};

const SLIDE: &str = r#"<robot name="test">
  <link name="base"/>
  <link name="anchor"><collision><geometry><sphere radius="0.25"/></geometry></collision></link>
  <link name="moving"><collision><geometry><sphere radius="0.25"/></geometry></collision></link>
  <joint name="mount" type="fixed">
    <parent link="base"/><child link="anchor"/><origin xyz="1.5 0 0"/>
  </joint>
  <joint name="slide" type="prismatic">
    <parent link="base"/><child link="moving"/><axis xyz="1 0 0"/>
    <limit lower="-0.1" upper="0.1" velocity="1" effort="1"/>
  </joint>
</robot>"#;

struct Fixture(PathBuf);

impl Fixture {
    fn new() -> Self {
        static NEXT: AtomicU64 = AtomicU64::new(0);
        let root = std::env::temp_dir().join(format!(
            "batchplan-startup-{}-{}",
            std::process::id(),
            NEXT.fetch_add(1, Ordering::Relaxed)
        ));
        fs::create_dir(&root).unwrap();
        Self(root)
    }

    fn options(&self) -> PlannerOptions {
        PlannerOptions {
            cache_dir: Some(self.0.join("cache")),
            device: DeviceKind::Cpu { threads: 1 },
            ..Default::default()
        }
    }

    fn cache_entries(&self) -> usize {
        fs::read_dir(self.0.join("cache")).unwrap().count()
    }
}

impl Drop for Fixture {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn tetrahedron(path: &Path, offset: f32) {
    let vertices = [
        [offset, 0.0, 0.0],
        [offset + 0.08, 0.0, 0.0],
        [offset, 0.08, 0.0],
        [offset, 0.0, 0.08],
    ];
    let mut bytes = vec![0; 80];
    bytes.extend(4u32.to_le_bytes());
    for triangle in [[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]] {
        bytes.extend([0; 12]);
        for vertex in triangle {
            for coordinate in vertices[vertex] {
                bytes.extend(coordinate.to_le_bytes());
            }
        }
        bytes.extend([0; 2]);
    }
    fs::write(path, bytes).unwrap();
}

#[test]
fn an_edit_to_the_mesh_the_fitter_opens_invalidates_the_cache() {
    let fixture = Fixture::new();
    let shadow = fixture.0.join("shadow");
    let package = fixture.0.join("robot & model's source");
    fs::create_dir_all(shadow.join("fixture")).unwrap();
    fs::create_dir(&package).unwrap();
    fs::write(
        package.join("package.xml"),
        "<package><name>fixture</name></package>",
    )
    .unwrap();
    tetrahedron(&shadow.join("fixture/mesh.stl"), 0.0);
    let mesh = package.join("mesh.stl");
    tetrahedron(&mesh, 0.0);
    let urdf = SLIDE.replacen(
        "<sphere radius=\"0.25\"/>",
        "<mesh filename=\"package://fixture/mesh.stl\"/>",
        1,
    );
    let mut options = fixture.options();
    options.package_dirs = vec![shadow, package];

    let first = Planner::try_new(&urdf, None, &options).unwrap();
    tetrahedron(&mesh, 0.5);
    let updated = Planner::try_new(&urdf, None, &options).unwrap();
    assert_eq!(
        fixture.cache_entries(),
        2,
        "the same-size mesh edit needs a new key"
    );

    fs::remove_file(&mesh).unwrap();
    let error = Planner::try_new(&urdf, None, &options).unwrap_err();
    assert!(error.to_string().contains("fingerprinting mesh"));
    tetrahedron(&mesh, 0.5);

    options.cache_dir = None;
    let fresh = Planner::try_new(&urdf, None, &options).unwrap();
    assert_ne!(
        first.robot().collision_model().spheres,
        fresh.robot().collision_model().spheres
    );
    assert_eq!(
        updated.robot().collision_model(),
        fresh.robot().collision_model()
    );
}

#[test]
fn a_missing_visual_only_mesh_does_not_prevent_a_cached_fit() {
    let fixture = Fixture::new();
    let visual = fixture.0.join("visual.stl");
    let urdf = SLIDE.replace(
        "<link name=\"base\"/>",
        &format!(
            "<link name='base'><visual><geometry><mesh filename='{}'/></geometry></visual></link>",
            visual.display()
        ),
    );
    let options = fixture.options();
    let first = Planner::try_new(&urdf, None, &options).unwrap();
    fs::write(
        visual,
        "a visual mesh that the collision fitter never opens",
    )
    .unwrap();
    let reused = Planner::try_new(&urdf, None, &options).unwrap();
    assert_eq!(fixture.cache_entries(), 1);
    assert_eq!(
        first.robot().collision_model(),
        reused.robot().collision_model()
    );
}

#[test]
fn changing_the_hand_count_refits_spheres_with_the_derived_budget() {
    let fixture = Fixture::new();
    let mut options = fixture.options();
    options.ee_links = vec!["moving".into()];
    let single = Planner::try_new(SLIDE, None, &options).unwrap();
    let fit = single.robot().qualify(&Default::default()).unwrap();
    assert_eq!(fit.budget.unwrap().spheres, 64);

    options.ee_links.push("anchor".into());
    let dual = Planner::try_new(SLIDE, None, &options).unwrap();
    let fit = dual.robot().qualify(&Default::default()).unwrap();
    assert_eq!(fit.budget.unwrap().spheres, 128);
    assert_eq!(fixture.cache_entries(), 2);
}

#[test]
fn changing_position_limits_recomputes_the_ignored_pairs() {
    let fixture = Fixture::new();
    let mut options = fixture.options();
    let narrow = Planner::try_new(SLIDE, None, &options).unwrap();
    options.joint_limits.insert(
        "slide".into(),
        JointLimits {
            position: Some([-2.0, 2.0]),
            ..Default::default()
        },
    );
    let wider = Planner::try_new(SLIDE, None, &options).unwrap();
    let cached = Planner::try_new(SLIDE, None, &options).unwrap();
    options.cache_dir = None;
    let fresh = Planner::try_new(SLIDE, None, &options).unwrap();

    assert_ne!(
        narrow.robot().collision_model().self_collision_ignore,
        fresh.robot().collision_model().self_collision_ignore,
        "the wider slide range brings the moving link within reach of the anchor"
    );
    assert_eq!(fixture.cache_entries(), 2);
    assert_eq!(
        wider.robot().collision_model(),
        fresh.robot().collision_model()
    );
    assert_eq!(
        cached.robot().collision_model(),
        fresh.robot().collision_model()
    );
}

#[test]
fn bounded_sphere_settings_reach_the_fitter_and_separate_cache_entries() {
    let fixture = Fixture::new();
    let urdf = SLIDE.replace(
        r#"<sphere radius="0.25"/>"#,
        r#"<box size="0.08 0.08 0.08"/>"#,
    );
    let mut options = fixture.options();
    options.sphere_budget = Some(17);
    for (enforce, penetration, entries) in [
        (false, 0.0, 1),
        (false, 0.002, 1),
        (true, 0.0, 2),
        (true, 0.002, 3),
    ] {
        options.sphere_enforce_mesh_bounds = enforce;
        options.sphere_max_mesh_penetration = penetration;
        let planner = Planner::try_new(&urdf, None, &options).unwrap();
        let fit = planner.robot().qualify(&Default::default()).unwrap();
        assert_eq!(fit.links.len(), 2, "both boxes have fitted spheres");
        let sphere_count: usize = fit.links.iter().map(|link| link.spheres).sum();
        assert!(sphere_count <= 17, "the fit used {sphere_count} spheres");
        let overhang = fit
            .links
            .iter()
            .map(|link| link.overhang)
            .fold(0.0, f32::max);
        if enforce {
            assert!(
                overhang <= penetration + 1e-6,
                "{overhang} exceeds {penetration} m"
            );
        } else {
            assert!(
                overhang > 0.002,
                "the unbounded fit has {overhang} m of overhang"
            );
        }
        assert_eq!(
            fixture.cache_entries(),
            entries,
            "each effective fitting policy has its own entry"
        );
    }
}

#[test]
fn invalid_mesh_penetration_is_rejected_before_loading_a_robot() {
    for value in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, -0.001] {
        let options = PlannerOptions {
            sphere_max_mesh_penetration: value,
            ..Default::default()
        };
        let error = Planner::try_new(SLIDE, None, &options).unwrap_err();
        assert!(error.to_string().contains("sphere_max_mesh_penetration"));
    }
}

#[test]
fn startup_overrides_merge_with_the_limits_file_and_keep_repeated_ros_scopes() {
    let fixture = Fixture::new();
    let limits = fixture.0.join("limits.yaml");
    let params = fixture.0.join("params.yaml");
    fs::write(&limits, "joint_limits:\n  robot/arm.slide: {has_acceleration_limits: true, max_acceleration: 1.5}\n").unwrap();
    fs::write(
        &params,
        r#"
/**:
  ros__parameters:
    joint_limits:
      robot/arm.slide:
        has_velocity_limits: true
        max_velocity: 2
/**:
  ros__parameters:
    joint_limits.robot/arm.slide.has_jerk_limits: true
    joint_limits.robot/arm.slide.max_jerk: 3
/other_node:
  ros__parameters:
    joint_limits.robot/arm.slide.has_position_limits: true
"#,
    )
    .unwrap();
    let args = [
        "planner".into(),
        "--ros-args".into(),
        "--params-file".into(),
        params.display().to_string(),
        "-p".into(),
        "limit_test:joint_limits.robot/arm.slide.max_velocity:=1.0".into(),
    ];
    let context = Context::new(args.iter().cloned(), InitOptions::default()).unwrap();
    let executor = context.create_basic_executor();
    let node = executor.create_node("limit_test").unwrap();
    let loaded = JointLimitParameters::try_new(&node, limits.to_str().unwrap(), &args).unwrap();
    let limit = loaded.limits["robot/arm.slide"];
    assert_eq!(limit.velocity, Some(1.0), "the scoped CLI override wins");
    assert_eq!(
        limit.acceleration,
        Some(1.5),
        "the base file supplies unrelated fields"
    );
    assert_eq!(
        limit.jerk,
        Some(3.0),
        "both wildcard blocks contribute limits"
    );
    assert_eq!(limit.position, None, "other nodes' parameters do not apply");
    assert!(matches!(
        node.declare_parameter::<ParameterValue>("joint_limits.robot/arm.slide.max_velocity")
            .read_only(),
        Err(DeclarationError::AlreadyDeclared)
    ));
}

#[test]
fn an_invalid_enabled_override_reports_its_parameter_name() {
    let fixture = Fixture::new();
    let limits = fixture.0.join("limits.yaml");
    fs::write(
        &limits,
        "joint_limits:\n  slide: {has_velocity_limits: true, max_velocity: 0.1}\n",
    )
    .unwrap();
    let args = [
        "planner",
        "--ros-args",
        "-p",
        "joint_limits.slide.max_velocity:=-1.0",
    ]
    .map(str::to_string);
    let context = Context::new(args.iter().cloned(), InitOptions::default()).unwrap();
    let executor = context.create_basic_executor();
    let node = executor.create_node("invalid_limit_test").unwrap();
    let error = JointLimitParameters::try_new(&node, limits.to_str().unwrap(), &args).unwrap_err();
    assert_eq!(
        error.to_string(),
        "joint_limits.slide.max_velocity must be positive, got -1"
    );
}
