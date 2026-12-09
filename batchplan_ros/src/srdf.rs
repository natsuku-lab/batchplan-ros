//! MoveIt's planning groups, end effectors and virtual joints, resolved against the URDF's joints.

use std::collections::{BTreeMap, HashSet};

use anyhow::{Context, Result, bail};
use roxmltree::{Document, Node};

/// The URDF joints used to resolve MoveIt groups and joint limit overrides.
pub struct Tree {
    joints: Vec<Joint>,
}

struct Joint {
    name: String,
    parent: String,
    child: String,
    kind: String,
}

impl Tree {
    pub fn parse(urdf: &str) -> Result<Self> {
        let doc = Document::parse(urdf).context("parsing the URDF")?;
        let child = |n: Node, tag: &str| {
            n.children()
                .find(|c| c.has_tag_name(tag))
                .and_then(|c| c.attribute("link"))
                .map(str::to_string)
        };
        let joints = doc
            .root_element()
            .children()
            .filter(|n| n.has_tag_name("joint"))
            .map(|n| {
                let name = n
                    .attribute("name")
                    .context("a URDF joint without a name")?
                    .to_string();
                let parent =
                    child(n, "parent").with_context(|| format!("joint '{name}' has no parent"))?;
                let child =
                    child(n, "child").with_context(|| format!("joint '{name}' has no child"))?;
                Ok(Joint {
                    name,
                    parent,
                    child,
                    kind: n.attribute("type").unwrap_or_default().to_string(),
                })
            })
            .collect::<Result<_>>()?;
        Ok(Self { joints })
    }

    /// The link no joint has as its child.
    pub fn root(&self) -> Option<&str> {
        let children: HashSet<&str> = self.joints.iter().map(|j| j.child.as_str()).collect();
        self.joints
            .iter()
            .map(|j| j.parent.as_str())
            .find(|p| !children.contains(p))
    }

    /// The names batchplan accepts after expanding planar and floating URDF joints.
    pub fn has_limit_joint(&self, name: &str) -> bool {
        let component = name.rsplit_once('_');
        self.joints.iter().any(|joint| match joint.kind.as_str() {
            "planar" => matches!(component, Some((base, "x" | "y" | "theta")) if base == joint.name),
            "floating" => {
                matches!(component, Some((base, "x" | "y" | "z" | "rx" | "ry" | "rz")) if base == joint.name)
            }
            _ => joint.name == name,
        })
    }

    fn parent_joint(&self, link: &str) -> Option<&Joint> {
        self.joints.iter().find(|j| j.child == link)
    }
}

#[derive(Default)]
struct Group {
    chains: Vec<(String, String)>,
    joints: Vec<String>,
    links: Vec<String>,
    subgroups: Vec<String>,
}

#[derive(Default)]
pub struct Srdf {
    disabled_collisions: Vec<(String, String)>,
    groups: BTreeMap<String, Group>,
    /// End effectors' parent links: the frames pose goals usually name.
    end_effector_links: Vec<String>,
    /// Each virtual joint's name and parent frame, which its transform places the robot's root in.
    virtual_joints: Vec<(String, String)>,
}

impl Srdf {
    pub fn parse(text: &str) -> Result<Self> {
        let doc = Document::parse(text).context("parsing the SRDF")?;
        let attr = |n: Node, a: &str| {
            n.attribute(a)
                .map(str::to_string)
                .with_context(|| format!("SRDF <{}> without {a}", n.tag_name().name()))
        };
        let mut srdf = Srdf::default();
        for n in doc.root_element().children().filter(Node::is_element) {
            match n.tag_name().name() {
                "disable_collisions" => srdf
                    .disabled_collisions
                    .push((attr(n, "link1")?, attr(n, "link2")?)),
                "group" => {
                    let mut group = Group::default();
                    for c in n.children().filter(Node::is_element) {
                        match c.tag_name().name() {
                            "chain" => group
                                .chains
                                .push((attr(c, "base_link")?, attr(c, "tip_link")?)),
                            "joint" => group.joints.push(attr(c, "name")?),
                            "link" => group.links.push(attr(c, "name")?),
                            "group" => group.subgroups.push(attr(c, "name")?),
                            _ => {}
                        }
                    }
                    srdf.groups.insert(attr(n, "name")?, group);
                }
                "end_effector" => srdf.end_effector_links.push(attr(n, "parent_link")?),
                "virtual_joint" => srdf
                    .virtual_joints
                    .push((attr(n, "name")?, attr(n, "parent_frame")?)),
                _ => {}
            }
        }
        Ok(srdf)
    }

    pub fn has_group(&self, name: &str) -> bool {
        self.groups.contains_key(name)
    }

    pub fn disabled_collisions(&self) -> &[(String, String)] {
        &self.disabled_collisions
    }

    /// The joints `group` moves, as MoveIt resolves them: a chain's joints from its tip up to its
    /// base, each listed link's parent joint, each listed joint, and those of nested groups.
    pub fn group_joints(&self, name: &str, tree: &Tree) -> Result<Vec<String>> {
        let mut joints = vec![];
        self.collect(name, tree, &mut joints, &mut HashSet::new())?;
        Ok(joints)
    }

    fn collect(
        &self,
        name: &str,
        tree: &Tree,
        out: &mut Vec<String>,
        seen: &mut HashSet<String>,
    ) -> Result<()> {
        if !seen.insert(name.to_string()) {
            bail!("group '{name}' contains itself");
        }
        let group = self
            .groups
            .get(name)
            .with_context(|| format!("unknown group '{name}'"))?;
        let mut push = |joint: &str| {
            if !out.iter().any(|j| j == joint) {
                out.push(joint.to_string());
            }
        };
        for (base, tip) in &group.chains {
            let mut link = tip.as_str();
            while link != base {
                let joint = tree
                    .parent_joint(link)
                    .with_context(|| format!("chain {base} → {tip}: {base} is not above {tip}"))?;
                push(&joint.name);
                link = &joint.parent;
            }
        }
        for link in &group.links {
            if let Some(joint) = tree.parent_joint(link) {
                push(&joint.name);
            }
        }
        group.joints.iter().for_each(|j| push(j));
        for sub in &group.subgroups {
            self.collect(sub, tree, out, seen)?;
        }
        Ok(())
    }

    /// Frames pose goals may name: end effectors' parent links and chain tips.
    pub fn tips(&self) -> Vec<String> {
        let mut tips = self.end_effector_links.clone();
        let chains = self.groups.values().flat_map(|g| &g.chains);
        for (_, tip) in chains {
            if !tips.contains(tip) {
                tips.push(tip.clone());
            }
        }
        tips
    }

    pub fn virtual_joints(&self) -> &[(String, String)] {
        &self.virtual_joints
    }
}
