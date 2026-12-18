///|
/// Topological and physical validation diagnostics for URDF robots.

///|
#derive(Debug, Eq)
pub(all) enum Severity {
  /// Severity of a `Diagnostic`: `Info`/`Warning` are advisory, `Error` means
  /// the model is invalid (for example `Robot::to_urdf_file_checked` aborts).
  Info
  Warning
  Error
}

///|
/// True only for `Severity::Error`; `Info` and `Warning` diagnostics do not
/// fail validation.
pub fn Severity::is_error(self : Severity) -> Bool {
  match self {
    Error => true
    _ => false
  }
}

///|
/// All severity values in increasing order of severity: `[Info, Warning, Error]`.
pub fn Severity::all() -> Array[Severity] {
  [Info, Warning, Error]
}

///|
/// One validation finding about a robot model; see the variants for the
/// topological and physical checks performed by `Robot::diagnostics`.
#derive(Debug, Eq)
pub(all) enum Diagnostic {
  /// A single validation finding about a robot model. Variants carry the
  /// offending link/joint name (and a detail string or value where relevant).
  /// Topological checks: empty robot, duplicate link/joint names, missing
  /// parent/child link references, self-loop joints, links with multiple
  /// parent joints, kinematic cycles, disconnected graphs (multiple root
  /// links), zero-length axes, missing or invalid joint limits, and invalid
  /// mimic joints (unknown target or mimic cycle). Physical checks: invalid
  /// geometry dimensions, non-positive mass, and non-physical inertia tensors
  /// (non-positive principal moments or violation of the triangle inequality).
  EmptyRobot(String)
  DuplicateLinkName(String)
  DuplicateJointName(String)
  MissingParentLink(String, String)
  MissingChildLink(String, String)
  SelfLoopJoint(String, String)
  MultipleParentJoints(String)
  KinematicCycle(String)
  DisconnectedGraph(String)
  ZeroJointAxis(String)
  MissingJointLimit(String)
  InvalidJointLimit(String, String)
  InvalidMimicJoint(String, String)
  InvalidGeometry(String, String)
  NonPositiveMass(String, Double)
  NonPhysicalInertia(String, String)
}

///|
/// Classifies this diagnostic. Mass/inertia problems are reported as
/// `Warning`; every structural problem (duplicates, missing references,
/// cycles, invalid limits, bad geometry) is an `Error`.
pub fn Diagnostic::severity(self : Diagnostic) -> Severity {
  match self {
    NonPositiveMass(_, _) | NonPhysicalInertia(_, _) => Warning
    _ => Error
  }
}

///|
/// Human-readable one-line description of the diagnostic, including the
/// offending link/joint name and a detail string where applicable.
pub fn Diagnostic::message(self : Diagnostic) -> String {
  match self {
    EmptyRobot(name) => "robot \"\{name}\" has no links"
    DuplicateLinkName(name) => "duplicate link name: \{name}"
    DuplicateJointName(name) => "duplicate joint name: \{name}"
    MissingParentLink(joint, link) =>
      "joint \"\{joint}\" references missing parent link \"\{link}\""
    MissingChildLink(joint, link) =>
      "joint \"\{joint}\" references missing child link \"\{link}\""
    SelfLoopJoint(joint, link) =>
      "joint \"\{joint}\" connects link \"\{link}\" to itself"
    MultipleParentJoints(link) =>
      "link \"\{link}\" has more than one parent joint"
    KinematicCycle(link) => "kinematic cycle involving link \"\{link}\""
    DisconnectedGraph(link) =>
      "robot has multiple root links (for example \"\{link}\")"
    ZeroJointAxis(joint) => "joint \"\{joint}\" has a zero-length axis"
    MissingJointLimit(joint) => "joint \"\{joint}\" requires a <limit> element"
    InvalidJointLimit(joint, detail) =>
      "joint \"\{joint}\" has an invalid limit: \{detail}"
    InvalidMimicJoint(joint, detail) =>
      "joint \"\{joint}\" has an invalid mimic: \{detail}"
    InvalidGeometry(link, detail) =>
      "link \"\{link}\" has invalid geometry: \{detail}"
    NonPositiveMass(link, mass) =>
      "link \"\{link}\" has non-positive mass: \{mass}"
    NonPhysicalInertia(link, detail) =>
      "link \"\{link}\" has non-physical inertia: \{detail}"
  }
}

///|
fn is_finite(v : Double) -> Bool {
  !v.is_nan() && !v.is_inf()
}

///|
fn geometry_problem(geometry : Geometry) -> String? {
  match geometry {
    Box((sx, sy, sz)) =>
      if !is_finite(sx) ||
        !is_finite(sy) ||
        !is_finite(sz) ||
        sx <= 0.0 ||
        sy <= 0.0 ||
        sz <= 0.0 {
        Some("box dimensions must be finite and positive")
      } else {
        None
      }
    Cylinder(radius, length) =>
      if !is_finite(radius) ||
        !is_finite(length) ||
        radius <= 0.0 ||
        length <= 0.0 {
        Some("cylinder radius and length must be finite and positive")
      } else {
        None
      }
    Sphere(radius) =>
      if !is_finite(radius) || radius <= 0.0 {
        Some("sphere radius must be finite and positive")
      } else {
        None
      }
    Mesh(filename, scale) =>
      if filename == "" {
        Some("mesh filename must not be empty")
      } else {
        match scale {
          Some((sx, sy, sz)) =>
            if !is_finite(sx) || !is_finite(sy) || !is_finite(sz) {
              Some("mesh scale must be finite")
            } else {
              None
            }
          None => None
        }
      }
  }
}

///|
fn inertia_problem(inertia : Inertia) -> String? {
  let ixx = inertia.ixx
  let iyy = inertia.iyy
  let izz = inertia.izz
  let ixy = inertia.ixy
  let ixz = inertia.ixz
  let iyz = inertia.iyz
  if !is_finite(ixx) ||
    !is_finite(iyy) ||
    !is_finite(izz) ||
    !is_finite(ixy) ||
    !is_finite(ixz) ||
    !is_finite(iyz) {
    return Some("inertia components must be finite")
  }
  if ixx <= 0.0 || iyy <= 0.0 || izz <= 0.0 {
    return Some("principal moments must be positive")
  }
  // Full 3x3 symmetric positive-definiteness via Sylvester's criterion.
  let m2 = ixx * iyy - ixy * ixy
  let det = ixx * (iyy * izz - iyz * iyz) -
    ixy * (ixy * izz - iyz * ixz) +
    ixz * (ixy * iyz - iyy * ixz)
  if m2 <= 0.0 || det <= 0.0 {
    return Some("inertia tensor is not positive definite")
  }
  // Principal triangle inequality: lambda_i + lambda_j >= lambda_k holds iff
  // M = (tr(I)/2)*I_3 - I is positive semidefinite.
  let half_trace = 0.5 * (ixx + iyy + izz)
  let mxx = half_trace - ixx
  let myy = half_trace - iyy
  let mzz = half_trace - izz
  let tol = 1.0e-12
  if mxx < -tol || myy < -tol || mzz < -tol {
    return Some("principal triangle inequality violated")
  }
  let m_xy = mxx * myy - ixy * ixy
  let m_xz = mxx * mzz - ixz * ixz
  let m_yz = myy * mzz - iyz * iyz
  let m_det = mxx * (myy * mzz - iyz * iyz) -
    ixy * (ixy * mzz + iyz * ixz) -
    ixz * (ixy * iyz + myy * ixz)
  if m_xy < -tol || m_xz < -tol || m_yz < -tol || m_det < -tol {
    return Some("principal triangle inequality violated")
  }

  //
  None
}

///|
/// Names of every link that is the child of at least one joint.
fn child_link_names(robot : Robot) -> Map[String, Unit] {
  let children : Map[String, Unit] = Map([])
  for joint in robot.joints {
    children.set(joint.child, ())
  }

  //
  children
}

///|
/// Returns the unique root link, or `None` when there are zero or several.
pub fn Robot::root_link(self : Robot) -> String? {
  let child_names = child_link_names(self)
  let mut root : String? = None
  let mut count = 0
  for link in self.links {
    if !child_names.contains(link.name) {
      count = count + 1
      if root is None {
        root = Some(link.name)
      }
    }
  }

  //
  if count == 1 {
    root
  } else {
    None
  }
}

///|
/// Runs the full validation suite and returns every problem found. Checks:
/// empty robot; duplicate link and joint names; joints referencing missing
/// parent/child links; self-loop joints; links with more than one parent
/// joint; zero-length axes on revolute/continuous/prismatic/planar joints;
/// missing `<limit>` on revolute/prismatic joints and invalid limits
/// (negative effort/velocity, lower bound above upper); mimic joints with an
/// unknown target or a mimic cycle; kinematic cycles via parent-pointer
/// traversal; more than one root link (disconnected graph); invalid geometry
/// dimensions (non-positive box/cylinder/sphere sizes, empty mesh filename);
/// non-positive mass; and non-physical inertia (non-positive principal
/// moments or violated triangle inequality). Severity per diagnostic is
/// given by `Diagnostic::severity`.
pub fn Robot::diagnostics(self : Robot) -> Array[Diagnostic] {
  let out : Array[Diagnostic] = []
  let n_links = self.links.length()
  if n_links == 0 {
    out.push(EmptyRobot(self.name))
  }

  //
  // Name lookups used throughout the checks; built once up front.
  let link_names : Map[String, Unit] = Map([])
  for link in self.links {
    link_names.set(link.name, ())
  }
  let joint_by_name : Map[String, Joint] = Map([])
  for joint in self.joints {
    joint_by_name.set(joint.name, joint)
  }

  //
  // Duplicate link names.
  let link_counts : Map[String, Int32] = Map([])
  for link in self.links {
    link_counts.set(link.name, link_counts.get(link.name).unwrap_or(0) + 1)
  }
  let reported_links : Map[String, Bool] = Map([])
  for link in self.links {
    if link_counts.get(link.name).unwrap_or(0) > 1 &&
      !reported_links.get(link.name).unwrap_or(false) {
      reported_links.set(link.name, true)
      out.push(DuplicateLinkName(link.name))
    }
  }

  //
  // Duplicate joint names.
  let joint_counts : Map[String, Int32] = Map([])
  for joint in self.joints {
    joint_counts.set(joint.name, joint_counts.get(joint.name).unwrap_or(0) + 1)
  }
  let reported_joints : Map[String, Bool] = Map([])
  for joint in self.joints {
    if joint_counts.get(joint.name).unwrap_or(0) > 1 &&
      !reported_joints.get(joint.name).unwrap_or(false) {
      reported_joints.set(joint.name, true)
      out.push(DuplicateJointName(joint.name))
    }
  }

  //
  // Parent/child references, self loops, and joint-level checks.
  let child_counts : Map[String, Int32] = Map([])
  for joint in self.joints {
    if !link_names.contains(joint.parent) {
      out.push(MissingParentLink(joint.name, joint.parent))
    }
    if !link_names.contains(joint.child) {
      out.push(MissingChildLink(joint.name, joint.child))
    }
    if joint.parent == joint.child {
      out.push(SelfLoopJoint(joint.name, joint.parent))
    }
    child_counts.set(
      joint.child,
      child_counts.get(joint.child).unwrap_or(0) + 1,
    )
    match joint.joint_type {
      Revolute | Continuous | Prismatic | Planar =>
        if !is_finite(joint.axis.0) ||
          !is_finite(joint.axis.1) ||
          !is_finite(joint.axis.2) ||
          v3_len(joint.axis) < 1.0e-12 {
          out.push(ZeroJointAxis(joint.name))
        }
      _ => ()
    }
    match joint.joint_type {
      Revolute | Prismatic =>
        match joint.limit {
          None => out.push(MissingJointLimit(joint.name))
          Some(limit) => {
            if !is_finite(limit.effort) || limit.effort < 0.0 {
              out.push(
                InvalidJointLimit(
                  joint.name,
                  "effort must be finite and non-negative",
                ),
              )
            }
            if !is_finite(limit.velocity) || limit.velocity < 0.0 {
              out.push(
                InvalidJointLimit(
                  joint.name,
                  "velocity must be finite and non-negative",
                ),
              )
            }
            match limit.lower {
              Some(lower) =>
                if !is_finite(lower) {
                  out.push(
                    InvalidJointLimit(joint.name, "lower bound must be finite"),
                  )
                }
              None => ()
            }
            match limit.upper {
              Some(upper) =>
                if !is_finite(upper) {
                  out.push(
                    InvalidJointLimit(joint.name, "upper bound must be finite"),
                  )
                }
              None => ()
            }
            match (limit.lower, limit.upper) {
              (Some(lower), Some(upper)) =>
                if is_finite(lower) && is_finite(upper) && lower > upper {
                  out.push(InvalidJointLimit(joint.name, "lower exceeds upper"))
                }
              _ => ()
            }
          }
        }
      _ =>
        match joint.limit {
          Some(limit) => {
            if !is_finite(limit.effort) {
              out.push(InvalidJointLimit(joint.name, "effort must be finite"))
            }
            if !is_finite(limit.velocity) {
              out.push(InvalidJointLimit(joint.name, "velocity must be finite"))
            }
            match limit.lower {
              Some(lower) =>
                if !is_finite(lower) {
                  out.push(
                    InvalidJointLimit(joint.name, "lower bound must be finite"),
                  )
                }
              None => ()
            }
            match limit.upper {
              Some(upper) =>
                if !is_finite(upper) {
                  out.push(
                    InvalidJointLimit(joint.name, "upper bound must be finite"),
                  )
                }
              None => ()
            }
            match (limit.lower, limit.upper) {
              (Some(lower), Some(upper)) =>
                if is_finite(lower) && is_finite(upper) && lower > upper {
                  out.push(InvalidJointLimit(joint.name, "lower exceeds upper"))
                }
              _ => ()
            }
          }
          None => ()
        }
    }

    //
    // Mimic target and mimic cycles.
    match joint.mimic {
      Some(mimic) =>
        if !joint_by_name.contains(mimic.joint) {
          out.push(
            InvalidMimicJoint(joint.name, "unknown target joint \{mimic.joint}"),
          )
        } else {
          let mut current = mimic.joint
          let mut seen = false
          for _ in 0..<self.joints.length() {
            if current == joint.name {
              seen = true
              break
            }
            let next : String? = match joint_by_name.get(current) {
              Some(other) =>
                match other.mimic {
                  Some(m) => Some(m.joint)
                  None => None
                }
              None => None
            }
            match next {
              Some(name) => current = name
              None => break
            }
          }
          if seen {
            out.push(InvalidMimicJoint(joint.name, "mimic cycle detected"))
          }
        }
      None => ()
    }
  }

  //
  // Links with multiple parents.
  for link in self.links {
    if child_counts.get(link.name).unwrap_or(0) > 1 {
      out.push(MultipleParentJoints(link.name))
    }
  }

  //
  // Cycle detection: walking parent pointers must terminate. `clean` memoizes
  // links whose parent chain is already known to be cycle-free, so a walk can
  // stop as soon as it reaches one instead of re-walking to the root.
  let parent_map : Map[String, String] = Map([])
  for joint in self.joints {
    if !parent_map.contains(joint.child) {
      parent_map.set(joint.child, joint.parent)
    }
  }
  let cycle_reported : Map[String, Bool] = Map([])
  let clean : Map[String, Unit] = Map([])
  for link in self.links {
    let path : Array[String] = []
    let visited : Map[String, Bool] = Map([])
    let mut current = link.name
    let mut steps = 0
    let mut cycle = false
    let mut done = false
    // A cycle-free walk never revisits a node (checked via `visited`), and
    // visits at most one node per joint plus the start, so this bound is
    // unreachable unless a cycle exists.
    let limit = self.joints.length() + 1
    while !done && steps < limit {
      if clean.contains(current) {
        done = true
        break
      }
      if visited.get(current).unwrap_or(false) {
        cycle = true
        break
      }
      visited.set(current, true)
      path.push(current)
      match parent_map.get(current) {
        Some(parent) => current = parent
        None => done = true
      }
      steps = steps + 1
    }
    if !cycle {
      for name in path {
        clean.set(name, ())
      }
    }
    if cycle && !cycle_reported.get(link.name).unwrap_or(false) {
      cycle_reported.set(link.name, true)
      out.push(KinematicCycle(link.name))
    }
  }

  //
  // Root count: a tree has exactly one root.
  let roots : Array[String] = []
  for link in self.links {
    if !child_counts.contains(link.name) {
      roots.push(link.name)
    }
  }
  if roots.length() > 1 {
    for i in 1..<roots.length() {
      out.push(DisconnectedGraph(roots[i]))
    }
  }

  //
  // Geometry, mass, and inertia checks.
  for link in self.links {
    for visual in link.visuals {
      match geometry_problem(visual.geometry) {
        Some(detail) => out.push(InvalidGeometry(link.name, detail))
        None => ()
      }
    }
    for collision in link.collisions {
      match geometry_problem(collision.geometry) {
        Some(detail) => out.push(InvalidGeometry(link.name, detail))
        None => ()
      }
    }
    match link.inertial {
      Some(inertial) => {
        if !is_finite(inertial.mass) || inertial.mass <= 0.0 {
          out.push(NonPositiveMass(link.name, inertial.mass))
        }
        match inertia_problem(inertial.inertia) {
          Some(detail) => out.push(NonPhysicalInertia(link.name, detail))
          None => ()
        }
      }
      None => ()
    }
  }

  //
  out
}

///|
/// True when `diagnostics()` reports at least one `Error`-severity problem;
/// warnings alone return `false`.
pub fn Robot::has_errors(self : Robot) -> Bool {
  self.diagnostics().any(fn(d) { d.severity().is_error() })
}

///|
/// Returns the URDF XML, aborting with the first error diagnostic if the
/// robot is not valid.
pub fn Robot::to_urdf_file_checked(self : Robot) -> String {
  for diagnostic in self.diagnostics() {
    if diagnostic.severity().is_error() {
      abort(diagnostic.message())
    }
  }

  //
  self.to_urdf_xml()
}
