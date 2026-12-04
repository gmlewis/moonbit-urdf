///|
/// Fluent builders for the URDF data model.
///
/// Every builder takes `self` by value and returns a new value; arrays are
/// copied before an element is appended so an original value is never mutated.

///|
pub fn Visual::new(
  geometry : Geometry,
  name~ : String? = None,
  origin~ : Origin = Origin::identity(),
  material~ : Material? = None,
) -> Visual {
  { name, origin, geometry, material, }
}

///|
/// Returns a copy of this visual with `name` set; the receiver is returned unmodified.
pub fn Visual::with_name(self : Visual, name : String) -> Visual {
  { ..self, name: Some(name), }
}

///|
/// Returns a copy of this visual with its `<origin>` replaced by `origin`.
pub fn Visual::with_origin(self : Visual, origin : Origin) -> Visual {
  { ..self, origin, }
}

///|
/// Returns a copy of this visual with `material` attached, replacing any existing material.
pub fn Visual::with_material(self : Visual, material : Material) -> Visual {
  { ..self, material: Some(material), }
}

///|
/// Returns a copy of this visual with a color-only material named `name` set to `color` (RGBA components in `[0, 1]`).
pub fn Visual::with_color(self : Visual, name : String, color : Rgba) -> Visual {
  { ..self, material: Some(Material::color_only(name, color)), }
}

///|
/// Builds a collision element for `geometry`; `name` defaults to no name and `origin` to the identity frame. Geometry dimensions are in metres.
pub fn Collision::new(
  geometry : Geometry,
  name~ : String? = None,
  origin~ : Origin = Origin::identity(),
) -> Collision {
  { name, origin, geometry, }
}

///|
/// Returns a copy of this collision with `name` set; the receiver is returned unmodified.
pub fn Collision::with_name(self : Collision, name : String) -> Collision {
  { ..self, name: Some(name), }
}

///|
/// Returns a copy of this collision with its `<origin>` replaced by `origin`.
pub fn Collision::with_origin(self : Collision, origin : Origin) -> Collision {
  { ..self, origin, }
}

///|
/// Builds the inertial properties of a link from `mass` in kilograms and `inertia` in kg·m^2; `origin` locates the center-of-mass frame relative to the link frame and defaults to the link frame.
pub fn Inertial::new(
  mass : Double,
  inertia : Inertia,
  origin~ : Origin = Origin::identity(),
) -> Inertial {
  { origin, mass, inertia, }
}

///|
/// Returns a copy of this inertial with its center-of-mass `origin` replaced.
pub fn Inertial::with_origin(self : Inertial, origin : Origin) -> Inertial {
  { ..self, origin, }
}

///|
/// Creates an empty link named `name` with no inertial, no visuals, no collisions and no extension nodes.
pub fn Link::new(name : String) -> Link {
  { name, inertial: None, visuals: [], collisions: [], extra: [], }
}

///|
/// Returns a copy of this link with `inertial` set, replacing any existing inertial.
pub fn Link::with_inertial(self : Link, inertial : Inertial) -> Link {
  { ..self, inertial: Some(inertial), }
}

///|
/// Returns a copy of this link with `visual` appended; the original link's array is left unmodified.
pub fn Link::add_visual(self : Link, visual : Visual) -> Link {
  let visuals = self.visuals.copy()
  visuals.push(visual)

  //
  { ..self, visuals, }
}

///|
/// Returns a copy of this link with `collision` appended; the original link's array is left unmodified.
pub fn Link::add_collision(self : Link, collision : Collision) -> Link {
  let collisions = self.collisions.copy()
  collisions.push(collision)

  //
  { ..self, collisions, }
}

///|
/// Returns a copy of this link with `node` appended to the verbatim extension nodes preserved on serialization.
pub fn Link::add_extra(self : Link, node : RawXmlNode) -> Link {
  let extra = self.extra.copy()
  extra.push(node)

  //
  { ..self, extra, }
}

///|
/// Builds a joint of `joint_type` connecting the `parent` link to the `child` link. `origin` locates the child frame relative to the parent at zero joint position; `axis` (default `(1, 0, 0)`) is the motion axis in the child frame — a unit vector, joint rotation in radians, prismatic travel in metres.
pub fn Joint::new(
  name : String,
  joint_type : JointType,
  parent~ : String,
  child~ : String,
  origin~ : Origin = Origin::identity(),
  axis~ : Vec3 = (1.0, 0.0, 0.0),
) -> Joint {
  {
    name,
    joint_type,
    origin,
    parent,
    child,
    axis,
    limit: None,
    dynamics: None,
    calibration: None,
    safety_controller: None,
    mimic: None,
    extra: [],
  }
}

///|
/// Builds a fixed joint (no motion) between `parent` and `child` with the given `origin`.
pub fn Joint::fixed(
  name : String,
  parent~ : String,
  child~ : String,
  origin~ : Origin = Origin::identity(),
) -> Joint {
  Joint::new(name, Fixed, parent~, child~, origin~)
}

///|
/// Builds a revolute joint rotating about `axis` (default z) whose `limit` is required; lower/upper are in radians, effort in N·m and velocity in rad/s.
pub fn Joint::revolute(
  name : String,
  parent~ : String,
  child~ : String,
  limit~ : JointLimit,
  origin~ : Origin = Origin::identity(),
  axis~ : Vec3 = (0.0, 0.0, 1.0),
) -> Joint {
  Joint::new(name, Revolute, parent~, child~, origin~, axis~).with_limit(limit)
}

///|
/// Builds a continuous (unbounded rotation) joint about `axis` (default z). `limit`, when given, carries effort (N·m) and velocity (rad/s); URDF ignores lower/upper for continuous joints.
pub fn Joint::continuous(
  name : String,
  parent~ : String,
  child~ : String,
  origin~ : Origin = Origin::identity(),
  axis~ : Vec3 = (0.0, 0.0, 1.0),
  limit~ : JointLimit? = None,
) -> Joint {
  let joint = Joint::new(name, Continuous, parent~, child~, origin~, axis~)

  //
  match limit {
    Some(lim) => joint.with_limit(lim)
    None => joint
  }
}

///|
/// Builds a prismatic joint translating along `axis` (default z) whose `limit` is required; lower/upper are in metres, effort in N and velocity in m/s.
pub fn Joint::prismatic(
  name : String,
  parent~ : String,
  child~ : String,
  limit~ : JointLimit,
  origin~ : Origin = Origin::identity(),
  axis~ : Vec3 = (0.0, 0.0, 1.0),
) -> Joint {
  Joint::new(name, Prismatic, parent~, child~, origin~, axis~).with_limit(limit)
}

///|
/// Builds a floating joint with six degrees of freedom between `parent` and `child`; `axis` and `limit` are not used.
pub fn Joint::floating(
  name : String,
  parent~ : String,
  child~ : String,
  origin~ : Origin = Origin::identity(),
) -> Joint {
  Joint::new(name, Floating, parent~, child~, origin~)
}

///|
/// Builds a planar joint allowing translation in the plane perpendicular to `axis` (default z) plus rotation about it.
pub fn Joint::planar(
  name : String,
  parent~ : String,
  child~ : String,
  origin~ : Origin = Origin::identity(),
  axis~ : Vec3 = (0.0, 0.0, 1.0),
) -> Joint {
  Joint::new(name, Planar, parent~, child~, origin~, axis~)
}

///|
/// Returns a copy of this joint with its `<origin>` replaced.
pub fn Joint::with_origin(self : Joint, origin : Origin) -> Joint {
  { ..self, origin, }
}

///|
/// Returns a copy of this joint with its axis of motion set to `axis`, which should be a unit vector.
pub fn Joint::with_axis(self : Joint, axis : Vec3) -> Joint {
  { ..self, axis, }
}

///|
/// Returns a copy of this joint with `limit` attached; required for revolute and prismatic joints (bounds in radians or metres respectively).
pub fn Joint::with_limit(self : Joint, limit : JointLimit) -> Joint {
  { ..self, limit: Some(limit), }
}

///|
/// Returns a copy of this joint with `dynamics` (viscous damping and Coulomb friction) attached.
pub fn Joint::with_dynamics(self : Joint, dynamics : JointDynamics) -> Joint {
  { ..self, dynamics: Some(dynamics), }
}

///|
/// Returns a copy of this joint with `calibration` (rising/falling reference positions, in the joint's units) attached.
pub fn Joint::with_calibration(
  self : Joint,
  calibration : JointCalibration,
) -> Joint {
  { ..self, calibration: Some(calibration), }
}

///|
/// Returns a copy of this joint with `controller` (soft position/velocity limits and stiffness gains) attached.
pub fn Joint::with_safety_controller(
  self : Joint,
  controller : SafetyController,
) -> Joint {
  { ..self, safety_controller: Some(controller), }
}

///|
/// Returns a copy of this joint coupled to another joint via `<mimic>`: this joint's position equals `multiplier * driver + offset`.
pub fn Joint::with_mimic(self : Joint, mimic : JointMimic) -> Joint {
  { ..self, mimic: Some(mimic), }
}

///|
/// Returns a copy of this joint with `node` appended to the verbatim extension nodes preserved on serialization.
pub fn Joint::add_extra(self : Joint, node : RawXmlNode) -> Joint {
  let extra = self.extra.copy()
  extra.push(node)

  //
  { ..self, extra, }
}

///|
/// Builds a `transmission_interface/SimpleTransmission` mapping one actuator onto one joint: `joint_name` and `actuator_name` both claim `hardware_interface`, and `reduction` is the actuator-to-joint mechanical reduction (1.0 means direct drive) stored as the actuator's `mechanical_reduction`.
pub fn Transmission::simple(
  name : String,
  joint_name : String,
  actuator_name : String,
  reduction~ : Double = 1.0,
  hardware_interface~ : String = "hardware_interface/EffortJointInterface",
) -> Transmission {
  {
    name,
    trans_type: "transmission_interface/SimpleTransmission",
    joints: [{ name: joint_name, hardware_interfaces: [hardware_interface], }],
    actuators: [
      {
        name: actuator_name,
        hardware_interfaces: [hardware_interface],
        mechanical_reduction: Some(reduction),
      },
    ],
  }
}

///|
/// Creates an empty robot named `name`. `version` is written to the `<robot>` element when set; `documentation` is emitted as an XML comment above the element. Links, joints, materials, transmissions and loop constraints all start empty.
pub fn Robot::new(
  name : String,
  version~ : String? = None,
  documentation~ : String = "",
) -> Robot {
  {
    name,
    version,
    documentation,
    materials: [],
    links: [],
    joints: [],
    transmissions: [],
    loop_constraints: [],
    extra: [],
  }
}

///|
/// Adds a closed-chain constraint (ignored by URDF readers, emitted as a
/// native `<equality><connect>` in MJCF).
pub fn Robot::add_loop_constraint(
  self : Robot,
  constraint : LoopConstraint,
) -> Robot {
  let loop_constraints = self.loop_constraints.copy()
  loop_constraints.push(constraint)

  //
  { ..self, loop_constraints, }
}

///|
/// Returns a copy of this robot with `version` set on the `<robot>` element.
pub fn Robot::with_version(self : Robot, version : String) -> Robot {
  { ..self, version: Some(version), }
}

///|
/// Returns a copy of this robot whose `documentation` string is emitted as an XML comment above the `<robot>` element.
pub fn Robot::with_documentation(self : Robot, documentation : String) -> Robot {
  { ..self, documentation, }
}

///|
/// Returns a copy of this robot with `material` appended to the named materials table.
pub fn Robot::add_material(self : Robot, material : Material) -> Robot {
  let materials = self.materials.copy()
  materials.push(material)

  //
  { ..self, materials, }
}

///|
/// Returns a copy of this robot with `link` appended to the link list; the original array is left unmodified.
pub fn Robot::add_link(self : Robot, link : Link) -> Robot {
  let links = self.links.copy()
  links.push(link)

  //
  { ..self, links, }
}

///|
/// Returns a copy of this robot with every link in `links` appended in order; the original array is left unmodified.
pub fn Robot::add_links(self : Robot, links : Array[Link]) -> Robot {
  let out = self.links.copy()
  for link in links {
    out.push(link)
  }

  //
  { ..self, links: out, }
}

///|
/// Returns a copy of this robot with `joint` appended to the joint list; the original array is left unmodified.
pub fn Robot::add_joint(self : Robot, joint : Joint) -> Robot {
  let joints = self.joints.copy()
  joints.push(joint)

  //
  { ..self, joints, }
}

///|
/// Returns a copy of this robot with every joint in `joints` appended in order; the original array is left unmodified.
pub fn Robot::add_joints(self : Robot, joints : Array[Joint]) -> Robot {
  let out = self.joints.copy()
  for joint in joints {
    out.push(joint)
  }

  //
  { ..self, joints: out, }
}

///|
/// Returns a copy of this robot with `transmission` appended to the transmission list; the original array is left unmodified.
pub fn Robot::add_transmission(
  self : Robot,
  transmission : Transmission,
) -> Robot {
  let transmissions = self.transmissions.copy()
  transmissions.push(transmission)

  //
  { ..self, transmissions, }
}

///|
/// Returns a copy of this robot with `node` appended to the verbatim extension nodes (e.g. `<gazebo>`) preserved on serialization.
pub fn Robot::add_extra(self : Robot, node : RawXmlNode) -> Robot {
  let extra = self.extra.copy()
  extra.push(node)

  //
  { ..self, extra, }
}

///|
/// Returns the first link named `name`, or `None` if no link in the list matches; names are not required to be unique.
pub fn Robot::get_link(self : Robot, name : String) -> Link? {
  for link in self.links {
    if link.name == name {
      return Some(link)
    }
  }

  //
  None
}

///|
/// Returns the first joint named `name`, or `None` if no joint in the list matches; names are not required to be unique.
pub fn Robot::get_joint(self : Robot, name : String) -> Joint? {
  for joint in self.joints {
    if joint.name == name {
      return Some(joint)
    }
  }

  //
  None
}

///|
/// Adds both a `Visual` and a matching `Collision` sharing `geometry` and
/// `origin` to this link in a single fluent call.
pub fn Link::with_body(
  self : Link,
  geometry : Geometry,
  name~ : String? = None,
  origin~ : Origin = Origin::identity(),
  material~ : Material? = None,
) -> Link {
  self
  .add_visual(Visual::new(geometry, name~, origin~, material~))

  //
  .add_collision(Collision::new(geometry, name~, origin~))
}

///|
/// Convenience shorthand for `Link::with_body` with an inline color material.
pub fn Link::with_colored_body(
  self : Link,
  geometry : Geometry,
  color_name : String,
  color : Rgba,
  name~ : String? = None,
  origin~ : Origin = Origin::identity(),
) -> Link {
  self.with_body(
    geometry,
    name~,
    origin~,
    material=Some(Material::color_only(color_name, color)),

    //
  )
}

///|
/// Couples this joint to `driver_joint` with `<mimic>` multiplier and offset:
/// `q_this = multiplier * q_driver + offset`.
pub fn Joint::mimic_joint(
  self : Joint,
  driver_joint : String,
  multiplier~ : Double = 1.0,
  offset~ : Double = 0.0,
) -> Joint {
  self.with_mimic({ joint: driver_joint, multiplier, offset, })
}

///|
/// Couples this joint to `driver_joint` through a mechanical gear reduction
/// `reduction` (e.g. `5.0` for a 5:1 planetary stage so output turns at `1/5`
/// the speed of `driver_joint`; negative values reverse direction).
pub fn Joint::with_gear_reduction(
  self : Joint,
  driver_joint : String,
  reduction : Double,
  offset~ : Double = 0.0,
) -> Joint {
  let mult = if reduction == 0.0 { 1.0 } else { 1.0 / reduction }

  //
  self.with_mimic({ joint: driver_joint, multiplier: mult, offset, })
}

///|
/// Adds `child` link AND attaches it to `parent` via a new `Joint` in one
/// fluent call — keeping serial kinematic trees concise and impossible to
/// leave disconnected.
pub fn Robot::attach_child(
  self : Robot,
  parent~ : String,
  joint_name~ : String,
  child : Link,
  joint_type~ : JointType = Fixed,
  origin~ : Origin = Origin::identity(),
  axis~ : Vec3 = (0.0, 0.0, 1.0),
  limit? : JointLimit,
  dynamics? : JointDynamics,
  mimic? : JointMimic,
) -> Robot {
  let mut joint = Joint::new(
    joint_name,
    joint_type,
    parent~,
    child=child.name,
    origin~,
    axis~,
  )
  match limit {
    Some(l) => joint = joint.with_limit(l)
    None => ()
  }
  match dynamics {
    Some(d) => joint = joint.with_dynamics(d)
    None => ()
  }
  match mimic {
    Some(m) => joint = joint.with_mimic(m)
    None => ()
  }

  //
  self.add_link(child).add_joint(joint)
}

///|
/// Adds `child` link and attaches it to `parent` with a `Fixed` joint.
pub fn Robot::attach_fixed(
  self : Robot,
  parent~ : String,
  joint_name~ : String,
  child : Link,
  origin~ : Origin = Origin::identity(),
) -> Robot {
  self.attach_child(parent~, joint_name~, child, joint_type=Fixed, origin~)
}

///|
/// Adds `child` link and attaches it to `parent` with a `Revolute` joint
/// (and optional `Transmission::simple` when `reduction` is provided).
pub fn Robot::attach_revolute(
  self : Robot,
  parent~ : String,
  joint_name~ : String,
  child : Link,
  limit~ : JointLimit,
  origin~ : Origin = Origin::identity(),
  axis~ : Vec3 = (0.0, 0.0, 1.0),
  dynamics? : JointDynamics,
  mimic? : JointMimic,
  reduction? : Double,
) -> Robot {
  let out = self.attach_child(
    parent~,
    joint_name~,
    child,
    joint_type=Revolute,
    origin~,
    axis~,
    limit~,
    dynamics?,
    mimic?,
  )

  //
  match reduction {
    Some(red) =>
      out.add_transmission(
        Transmission::simple(
          "\{joint_name}_trans",
          joint_name,
          "\{joint_name}_motor",
          reduction=red,
        ),
      )
    None => out
  }
}

///|
/// Adds `child` link and attaches it to `parent` with a `Continuous` joint
/// (and optional `Transmission::simple` when `reduction` is provided).
pub fn Robot::attach_continuous(
  self : Robot,
  parent~ : String,
  joint_name~ : String,
  child : Link,
  origin~ : Origin = Origin::identity(),
  axis~ : Vec3 = (0.0, 0.0, 1.0),
  limit? : JointLimit,
  dynamics? : JointDynamics,
  mimic? : JointMimic,
  reduction? : Double,
) -> Robot {
  let out = self.attach_child(
    parent~,
    joint_name~,
    child,
    joint_type=Continuous,
    origin~,
    axis~,
    limit?,
    dynamics?,
    mimic?,
  )

  //
  match reduction {
    Some(red) =>
      out.add_transmission(
        Transmission::simple(
          "\{joint_name}_trans",
          joint_name,
          "\{joint_name}_motor",
          reduction=red,
        ),
      )
    None => out
  }
}

///|
/// Adds `child` link and attaches it to `parent` with a `Prismatic` joint
/// (and optional `Transmission::simple` when `reduction` is provided).
pub fn Robot::attach_prismatic(
  self : Robot,
  parent~ : String,
  joint_name~ : String,
  child : Link,
  limit~ : JointLimit,
  origin~ : Origin = Origin::identity(),
  axis~ : Vec3 = (0.0, 0.0, 1.0),
  dynamics? : JointDynamics,
  mimic? : JointMimic,
  reduction? : Double,
) -> Robot {
  let out = self.attach_child(
    parent~,
    joint_name~,
    child,
    joint_type=Prismatic,
    origin~,
    axis~,
    limit~,
    dynamics?,
    mimic?,
  )

  //
  match reduction {
    Some(red) =>
      out.add_transmission(
        Transmission::simple(
          "\{joint_name}_trans",
          joint_name,
          "\{joint_name}_motor",
          reduction=red,
        ),
      )
    None => out
  }
}
