//! The fitted robot collision model and the inputs that determine it.

use std::borrow::Cow;
use std::collections::BTreeMap;
use std::collections::btree_map::Entry;
use std::fs::File;
use std::hash::Hasher;
use std::io::{ErrorKind, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

use anyhow::{Context, Result, bail, ensure};
use batchplan::{CollisionModel, Robot, RobotOptions, SphereGeometry};
use roxmltree::Document;

use crate::scene::Fnv;

// The 0.11 fork changes the fit's interior tests and sphere bounds.
const FIT: &str = "batchplan 0.11 fit robust-winding-inscribed-v2";

pub(crate) fn load(urdf: &str, mut options: RobotOptions, dir: Option<&Path>) -> Result<Robot> {
    let Some(dir) = dir else {
        return Ok(Robot::from_urdf(urdf, &options)?);
    };
    let meshes = Meshes::try_new(urdf, &options)?;
    let fingerprint = meshes.fingerprint()?;
    let key = key(urdf, &options, fingerprint);
    let path = dir.join(format!("{key:016x}.json"));
    if path.exists() {
        options.collision_model = Some(CollisionModel::load(&path)?);
        // The cached model already holds the SRDF's pairs.
        options.srdf = None;
        return Ok(Robot::from_urdf(&meshes.urdf, &options)?);
    }

    let robot = Robot::from_urdf(&meshes.urdf, &options)?;
    ensure!(
        meshes.fingerprint()? == fingerprint,
        "a collision mesh changed while fitting spheres"
    );
    std::fs::create_dir_all(dir).with_context(|| format!("creating {}", dir.display()))?;
    save(robot.collision_model(), &path)
        .with_context(|| format!("saving sphere cache {}", path.display()))?;
    Ok(robot)
}

fn key(urdf: &str, options: &RobotOptions, mesh_fingerprint: Option<u64>) -> u64 {
    let mut hash = Fnv::default();
    hash.write(FIT.as_bytes());
    hash.write(urdf.as_bytes());
    hash.write(options.srdf.as_deref().unwrap_or_default().as_bytes());
    hash.write(format!("{:?}", options.spheres).as_bytes());
    // The fit samples the effective joint ranges to select self-collision pairs.
    let positions: BTreeMap<_, _> = options
        .joint_limits
        .iter()
        .filter_map(|(joint, limits)| limits.position.map(|range| (joint, range)))
        .collect();
    for (joint, [lower, upper]) in positions {
        hash.write(b"\0position\0");
        hash.write(&(joint.len() as u64).to_le_bytes());
        hash.write(joint.as_bytes());
        hash.write(&lower.to_le_bytes());
        hash.write(&upper.to_le_bytes());
    }
    if let Some(fingerprint) = mesh_fingerprint {
        hash.write(b"\0meshes\0");
        hash.write(&fingerprint.to_le_bytes());
    }
    hash.finish()
}

struct Meshes<'a> {
    urdf: Cow<'a, str>,
    paths: Vec<PathBuf>,
}

impl<'a> Meshes<'a> {
    fn try_new(urdf: &'a str, options: &RobotOptions) -> Result<Self> {
        let doc = Document::parse(urdf)?;
        let geometry = match options.spheres.geometry {
            SphereGeometry::Collision => "collision",
            SphereGeometry::Visual => "visual",
        };
        let meshes = doc
            .root_element()
            .children()
            .filter(|node| node.has_tag_name("link"))
            .flat_map(|link| link.children().filter(|node| node.has_tag_name(geometry)))
            .flat_map(|shape| {
                shape
                    .children()
                    .filter(|node| node.has_tag_name("geometry"))
            })
            .flat_map(|geometry| geometry.children().filter(|node| node.has_tag_name("mesh")));
        let mut paths = BTreeMap::new();
        let mut resolved_urdf = String::new();
        let mut offset = 0;
        for mesh in meshes {
            let filename = mesh
                .attribute_node("filename")
                .context("mesh lacks filename")?;
            let uri = filename.value();
            let path = match paths.entry(uri) {
                Entry::Occupied(entry) => entry.into_mut(),
                Entry::Vacant(entry) => entry.insert(resolve_mesh(uri, &options.package_dirs)?),
            };
            // Pass the chosen package path to the fitter. Native paths outside UTF-8 keep their
            // URI and use the same manifest lookup in batchplan.
            if uri.starts_with("package://")
                && let Some(path) = path.to_str()
            {
                let range = filename.range_value();
                resolved_urdf.push_str(&urdf[offset..range.start]);
                push_attribute(&mut resolved_urdf, path);
                offset = range.end;
            }
        }
        let urdf = if offset == 0 {
            Cow::Borrowed(urdf)
        } else {
            resolved_urdf.push_str(&urdf[offset..]);
            Cow::Owned(resolved_urdf)
        };
        Ok(Self {
            urdf,
            paths: paths.into_values().collect(),
        })
    }

    fn fingerprint(&self) -> Result<Option<u64>> {
        if self.paths.is_empty() {
            return Ok(None);
        }
        let mut hash = Fnv::default();
        for path in &self.paths {
            let bytes = std::fs::read(path)
                .with_context(|| format!("fingerprinting mesh {}", path.display()))?;
            hash.write(&(bytes.len() as u64).to_le_bytes());
            hash.write(&bytes);
        }
        Ok(Some(hash.finish()))
    }
}

// Match batchplan 0.11's URDF loader. A package root owns the URI when its manifest names
// the package, even when the referenced mesh is missing.
fn resolve_mesh(uri: &str, directories: &[PathBuf]) -> Result<PathBuf> {
    let Some(rest) = uri.strip_prefix("package://") else {
        let path = PathBuf::from(uri.strip_prefix("file://").unwrap_or(uri));
        ensure!(
            path.is_absolute(),
            "mesh path {uri} is relative, and the URDF is given as text"
        );
        return Ok(path);
    };
    let (package, relative) = rest
        .split_once('/')
        .with_context(|| format!("invalid package mesh URI {uri}"))?;
    for directory in directories {
        for root in [directory.as_path(), &directory.join(package)] {
            if declares_package(root, package) {
                let path = root.join(relative);
                return std::path::absolute(&path).with_context(|| format!("resolving {uri}"));
            }
        }
    }
    bail!("cannot find package '{package}' for mesh {uri}")
}

fn declares_package(root: &Path, package: &str) -> bool {
    let Ok(manifest) = std::fs::read_to_string(root.join("package.xml")) else {
        return false;
    };
    let Ok(doc) = Document::parse(&manifest) else {
        return false;
    };
    doc.root_element()
        .children()
        .find(|node| node.has_tag_name("name"))
        .and_then(|node| node.text())
        .is_some_and(|name| name.trim() == package)
}

fn push_attribute(xml: &mut String, value: &str) {
    for character in value.chars() {
        xml.push_str(match character {
            '&' => "&amp;",
            '<' => "&lt;",
            '"' => "&quot;",
            '\'' => "&apos;",
            '\t' => "&#9;",
            '\n' => "&#10;",
            '\r' => "&#13;",
            _ => {
                xml.push(character);
                continue;
            }
        });
    }
}

fn save(model: &CollisionModel, path: &Path) -> std::io::Result<()> {
    static NEXT: AtomicU64 = AtomicU64::new(0);
    let (temporary, mut file) = loop {
        let sequence = NEXT.fetch_add(1, Ordering::Relaxed);
        let temporary = path.with_extension(format!("{}.{sequence}.tmp", std::process::id()));
        match File::create_new(&temporary) {
            Ok(file) => break (temporary, file),
            Err(error) if error.kind() == ErrorKind::AlreadyExists => continue,
            Err(error) => return Err(error),
        }
    };
    let result = (|| {
        file.write_all(model.to_json().as_bytes())?;
        file.sync_all()?;
        drop(file);
        std::fs::rename(&temporary, path)
    })();
    if result.is_err() {
        let _ = std::fs::remove_file(&temporary);
    }
    result
}

#[cfg(test)]
mod tests {
    use std::io::Read;

    use super::*;

    #[test]
    fn replacing_a_cache_file_keeps_open_readers_on_their_original_model() {
        let dir =
            std::env::temp_dir().join(format!("batchplan-cache-rename-{}", std::process::id()));
        std::fs::create_dir(&dir).unwrap();
        let path = dir.join("fit.json");
        let original = CollisionModel::default();
        let replacement = CollisionModel {
            source: Some("new fit".to_string()),
            ..Default::default()
        };

        super::save(&original, &path).unwrap();
        let mut reader = File::open(&path).unwrap();
        super::save(&replacement, &path).unwrap();
        let mut contents = String::new();
        reader.read_to_string(&mut contents).unwrap();
        drop(reader);
        let old = CollisionModel::from_json(&contents).unwrap();
        let new = CollisionModel::load(&path).unwrap();
        let entries = std::fs::read_dir(&dir).unwrap().count();
        std::fs::remove_dir_all(dir).unwrap();

        assert_eq!(old, original, "an open reader keeps its original JSON");
        assert_eq!(new, replacement, "new readers see the complete new JSON");
        assert_eq!(entries, 1, "the temporary file was published by rename");
    }
}
