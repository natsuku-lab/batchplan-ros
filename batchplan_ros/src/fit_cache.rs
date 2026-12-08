//! Inputs that determine a saved robot collision model.

use std::collections::{BTreeMap, BTreeSet};
use std::hash::Hasher;
use std::path::{Path, PathBuf};

use anyhow::{Context, Result, ensure};
use batchplan::RobotOptions;
use roxmltree::Document;

use crate::scene::Fnv;

/// Bump when batchplan changes the fitted spheres or the self-collision pairs saved with them.
const FIT: &str = "batchplan 0.19 fit";

pub(crate) fn path(
    dir: &Path,
    robot_urdf: &str,
    srdf: Option<&str>,
    options: &RobotOptions,
) -> Result<PathBuf> {
    let mut hash = Fnv::default();
    hash.write(FIT.as_bytes());
    hash.write(robot_urdf.as_bytes());
    hash.write(srdf.unwrap_or_default().as_bytes());
    hash.write(format!("{:?}", options.spheres).as_bytes());
    // The default sphere budget depends on the hands, and pairs are proven over joint ranges.
    hash.write(format!("{:?}", options.ee_links).as_bytes());
    let ranges: BTreeMap<_, _> = options
        .joint_limits
        .iter()
        .filter_map(|(joint, limits)| limits.position.map(|range| (joint, range)))
        .collect();
    hash.write(format!("{ranges:?}").as_bytes());

    // The partitioned URDF already includes each mesh URI, transform and scale.
    let doc = Document::parse(robot_urdf)?;
    let meshes: BTreeSet<_> = doc
        .root_element()
        .children()
        .filter(|n| n.has_tag_name("link"))
        .flat_map(|l| l.children().filter(|n| n.has_tag_name("collision")))
        .flat_map(|c| c.children().filter(|n| n.has_tag_name("geometry")))
        .flat_map(|g| g.children().filter(|n| n.has_tag_name("mesh")))
        .filter_map(|m| m.attribute("filename"))
        .collect();
    for uri in meshes {
        let file = robot_mesh_path(uri, &options.package_dirs)?;
        let bytes = std::fs::read(&file)
            .with_context(|| format!("reading mesh {uri} at {}", file.display()))?;
        hash.write(&(bytes.len() as u64).to_le_bytes());
        hash.write(&bytes);
    }
    Ok(dir.join(format!("{:016x}.json", hash.finish())))
}

/// Match batchplan's URDF loader: the first manifest naming the package wins, even if a later
/// overlay also contains the file. A search directory may be the package itself or its parent.
fn robot_mesh_path(uri: &str, directories: &[PathBuf]) -> Result<PathBuf> {
    let Some(rest) = uri.strip_prefix("package://") else {
        let path = Path::new(uri.strip_prefix("file://").unwrap_or(uri));
        ensure!(
            path.is_absolute(),
            "relative mesh path {uri} in a URDF given as text"
        );
        return Ok(path.to_path_buf());
    };
    let (package, relative) = rest
        .split_once('/')
        .with_context(|| format!("malformed mesh URI {uri}"))?;
    for base in directories {
        for root in [base.clone(), base.join(package)] {
            if package_name(&root).as_deref() == Some(package) {
                return Ok(root.join(relative));
            }
        }
    }
    anyhow::bail!("cannot find package '{package}' for mesh {uri}")
}

fn package_name(root: &Path) -> Option<String> {
    let manifest = std::fs::read_to_string(root.join("package.xml")).ok()?;
    let doc = Document::parse(&manifest).ok()?;
    let name = doc
        .root_element()
        .children()
        .find(|n| n.has_tag_name("name"))?;
    Some(name.text()?.trim().to_owned())
}
