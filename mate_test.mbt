///|
fn mate_near(a : Double, b : Double) -> Bool {
  (a - b).abs() < 1.0e-9
}

///|
fn mate_near_vec(
  a : (Double, Double, Double),
  b : (Double, Double, Double),
) -> Bool {
  mate_near(a.0, b.0) && mate_near(a.1, b.1) && mate_near(a.2, b.2)
}

///|
fn empty_robot() -> @urdf.Robot {
  @urdf.Robot::new("robot")
}

///|
test "mate connector stores millimetres and normalizes its axis" {
  // The URDF boundary is metres/radians; the shared connector stores mm/deg.
  let m = @urdf.MateConnector::from_m_rad(
    "m",
    (0.1, 0.0, 0.0),
    (0.0, 0.0, 0.0),
    axis=(0.0, 0.0, 5.0),
  )
  assert_true(mate_near(m.placement.trans.0, 100.0))
  assert_true(mate_near_vec(m.axis, (0.0, 0.0, 1.0)))
  let (xyz, rpy) = m.to_m_rad()
  assert_true(mate_near_vec(xyz, (0.1, 0.0, 0.0)))
  assert_true(mate_near_vec(rpy, (0.0, 0.0, 0.0)))
}

///|
test "snap mates applies offset along the parent axis" {
  let (origin, axis) = @urdf.snap_mates(
    @urdf.MateConnector::new("p"),
    @urdf.MateConnector::new("c"),
    offset=0.1,
  )
  assert_true(mate_near_vec(origin.xyz, (0.0, 0.0, 0.1)))
  assert_true(mate_near_vec(axis, (0.0, 0.0, 1.0)))
}

///|
test "snap mates inverts the child mate frame" {
  let (origin, axis) = @urdf.snap_mates(
    @urdf.MateConnector::new("p"),
    @urdf.MateConnector::from_mm_deg("c", z=100.0),
  )
  assert_true(mate_near_vec(origin.xyz, (0.0, 0.0, -0.1)))
  assert_true(mate_near_vec(axis, (0.0, 0.0, 1.0)))
}

///|
test "snap mates supports twist and axis flip" {
  let (origin, axis) = @urdf.snap_mates(
    @urdf.MateConnector::new("p"),
    @urdf.MateConnector::new("c"),
    offset=0.2,
    angle_rad=@math.PI / 2.0,
    flip_axis=true,
  )
  assert_true(mate_near_vec(origin.xyz, (0.0, 0.0, 0.2)))
  assert_true(mate_near_vec(axis, (0.0, 0.0, -1.0)))
  let rotated = @urdf.rotation_matrix_rpy(
    origin.rpy.0,
    origin.rpy.1,
    origin.rpy.2,
  )
  assert_true(mate_near_vec(rotated.apply((1.0, 0.0, 0.0)), (0.0, 1.0, 0.0)))
}

///|
test "snap mates flips the axis for a shaft entering a bore" {
  // The shared MatePair::resolve convention points a shaft/bore joint axis
  // against the child connector's own axis.
  let bore = @urdf.MateConnector::new(
    "bore",
    kind=@step_common.MateKind::CylindricalBore,
    gender=@step_common.MateGender::Female,
    diameter_mm=5.0,
  )
  let shaft = @urdf.MateConnector::new(
    "shaft",
    kind=@step_common.MateKind::CylindricalShaft,
    gender=@step_common.MateGender::Male,
    diameter_mm=5.0,
  )
  let (_, axis) = @urdf.snap_mates(bore, shaft)
  assert_true(mate_near_vec(axis, (0.0, 0.0, -1.0)))
  let (_, flipped) = @urdf.snap_mates(bore, shaft, flip_axis=true)
  assert_true(mate_near_vec(flipped, (0.0, 0.0, -1.0)))
}

///|
test "joint from mates follows the shaft/bore axis convention" {
  let joint = @urdf.Joint::from_mates(
    "drive",
    @urdf.JointType::Revolute,
    parent_link="housing",
    parent_mate=@urdf.MateConnector::new(
      "bore",
      kind=@step_common.MateKind::CylindricalBore,
      gender=@step_common.MateGender::Female,
      diameter_mm=5.0,
    ),
    child_link="shaft",
    child_mate=@urdf.MateConnector::new(
      "shaft",
      kind=@step_common.MateKind::CylindricalShaft,
      gender=@step_common.MateGender::Male,
      diameter_mm=5.0,
    ),
    limit=Some(@urdf.JointLimit::new(effort=1.0, velocity=1.0)),
  )
  assert_true(mate_near_vec(joint.axis, (0.0, 0.0, -1.0)))
}

///|
test "snap mates keeps plane-face axes that already oppose" {
  let top = @urdf.MateConnector::from_mm_deg(
    "top",
    z=30.0,
    kind=@step_common.MateKind::PlaneFace,
  )
  let bottom = @urdf.MateConnector::new(
    "bottom",
    axis=(0.0, 0.0, -1.0),
    kind=@step_common.MateKind::PlaneFace,
  )
  let (origin, axis) = @urdf.snap_mates(top, bottom)
  assert_true(mate_near_vec(origin.xyz, (0.0, 0.0, 0.03)))
  assert_true(mate_near_vec(axis, (0.0, 0.0, 1.0)))
}

///|
test "joint from a shared mate pair matches from_mates" {
  let parent = @urdf.MateConnector::new("p")
  let child = @urdf.MateConnector::new("c")
  let pair = @step_common.MatePair::new(
    parent="p",
    child="c",
    offset_mm=100.0,
    twist_deg=90.0,
    flip_axis=true,
  )
  let limit = @urdf.JointLimit::new(effort=1.0, velocity=1.0)
  let from_pair = @urdf.Joint::from_pair(
    "j",
    @urdf.JointType::Revolute,
    parent_link="a",
    parent_mate=parent,
    child_link="b",
    child_mate=child,
    pair~,
    limit=Some(limit),
  )
  let from_mates = @urdf.Joint::from_mates(
    "j",
    @urdf.JointType::Revolute,
    parent_link="a",
    parent_mate=parent,
    child_link="b",
    child_mate=child,
    offset=0.1,
    angle_rad=@math.PI / 2.0,
    flip_axis=true,
    limit=Some(limit),
  )
  assert_true(mate_near_vec(from_pair.origin.xyz, from_mates.origin.xyz))
  assert_true(mate_near_vec(from_pair.axis, from_mates.axis))
}

///|
test "joint from mates carries limit and dynamics" {
  let j = @urdf.Joint::from_mates(
    "hip",
    @urdf.JointType::Revolute,
    parent_link="body",
    parent_mate=@urdf.MateConnector::from_mm_deg("hip_port", x=50.0),
    child_link="leg",
    child_mate=@urdf.MateConnector::new("leg_port"),
    limit=Some(@urdf.JointLimit::new(effort=10.0, velocity=1.0)),
    dynamics=Some(@urdf.JointDynamics::new(damping=0.2)),
  )
  assert_eq(j.parent, "body")
  assert_eq(j.child, "leg")
  assert_true(mate_near_vec(j.origin.xyz, (0.05, 0.0, 0.0)))
  assert_true(j.limit is Some(_))
  assert_true(j.dynamics is Some(_))
}

///|
test "rebase to mate shifts all link frames" {
  let link = @urdf.Link::new("leg")
    .add_visual(
      @urdf.Visual::new(
        @urdf.Geometry::box_mm(10.0, 10.0, 10.0),
        origin=@urdf.Origin::from_mm_deg(x=200.0),
      ),
    )
    .add_collision(
      @urdf.Collision::new(
        @urdf.Geometry::box_mm(10.0, 10.0, 10.0),
        origin=@urdf.Origin::from_mm_deg(x=300.0),
      ),
    )
    .with_inertial(
      @urdf.Inertial::from_box(
        0.01,
        0.01,
        0.01,
        mass=1.0,
        origin=@urdf.Origin::from_mm_deg(x=400.0),
      ),
    )
  let rebased = link.rebase_to_mate(
    @urdf.MateConnector::from_mm_deg("mount", x=100.0),
  )
  assert_true(mate_near(rebased.visuals[0].origin.xyz.0, 0.1))
  assert_true(mate_near(rebased.collisions[0].origin.xyz.0, 0.2))
  match rebased.inertial {
    Some(i) => assert_true(mate_near(i.origin.xyz.0, 0.3))
    None => fail("expected inertial")
  }
  // The original link is untouched.
  assert_true(mate_near(link.visuals[0].origin.xyz.0, 0.2))
}

///|
test "forward kinematics of a planar arm" {
  let robot = empty_robot()
    .add_links([
      @urdf.Link::new("base"),
      @urdf.Link::new("link1"),
      @urdf.Link::new("link2"),
      @urdf.Link::new("tool"),
    ])
    .add_joints([
      @urdf.Joint::revolute(
        "j1",
        parent="base",
        child="link1",
        limit=@urdf.JointLimit::new(effort=1.0, velocity=1.0),
      ),
      @urdf.Joint::revolute(
        "j2",
        parent="link1",
        child="link2",
        origin=@urdf.Origin::new(xyz=(1.0, 0.0, 0.0)),
        limit=@urdf.JointLimit::new(effort=1.0, velocity=1.0),
      ),
      @urdf.Joint::fixed(
        "j3",
        parent="link2",
        child="tool",
        origin=@urdf.Origin::new(xyz=(1.0, 0.0, 0.0)),
      ),
    ])
  let q = Map([])
  q.set("j1", @math.PI / 2.0)
  q.set("j2", 0.0)
  let poses = robot.forward_kinematics(joint_positions=q)
  assert_true(mate_near_vec(poses.get("base").unwrap().trans, (0.0, 0.0, 0.0)))
  assert_true(mate_near_vec(poses.get("link2").unwrap().trans, (0.0, 1.0, 0.0)))
  assert_true(mate_near_vec(poses.get("tool").unwrap().trans, (0.0, 2.0, 0.0)))
  let q2 = Map([])
  q2.set("j1", @math.PI / 2.0)
  q2.set("j2", -@math.PI / 2.0)
  let poses2 = robot.forward_kinematics(joint_positions=q2)
  assert_true(mate_near_vec(poses2.get("tool").unwrap().trans, (1.0, 1.0, 0.0)))
}

///|
test "forward kinematics resolves mimic joints" {
  let robot = empty_robot()
    .add_links([
      @urdf.Link::new("base"),
      @urdf.Link::new("link1"),
      @urdf.Link::new("link2"),
    ])
    .add_joints([
      @urdf.Joint::revolute(
        "j1",
        parent="base",
        child="link1",
        limit=@urdf.JointLimit::new(effort=1.0, velocity=1.0),
      ),
      @urdf.Joint::revolute(
        "j2",
        parent="link1",
        child="link2",
        origin=@urdf.Origin::new(xyz=(1.0, 0.0, 0.0)),
        limit=@urdf.JointLimit::new(effort=1.0, velocity=1.0),
      ).with_mimic(@urdf.JointMimic::new("j1", multiplier=-2.0)),
    ])
  let q = Map([])
  q.set("j1", @math.PI / 2.0)
  let poses = robot.forward_kinematics(joint_positions=q)
  let link2 = poses.get("link2").unwrap()
  assert_true(mate_near_vec(link2.trans, (0.0, 1.0, 0.0)))
  assert_true(mate_near_vec(link2.apply_dir((1.0, 0.0, 0.0)), (0.0, -1.0, 0.0)))
}

///|
test "forward kinematics applies mimic offset" {
  let robot = empty_robot()
    .add_links([
      @urdf.Link::new("base"),
      @urdf.Link::new("link1"),
      @urdf.Link::new("link2"),
    ])
    .add_joints([
      @urdf.Joint::revolute(
        "j1",
        parent="base",
        child="link1",
        limit=@urdf.JointLimit::new(effort=1.0, velocity=1.0),
      ),
      @urdf.Joint::revolute(
        "j2",
        parent="link1",
        child="link2",
        limit=@urdf.JointLimit::new(effort=1.0, velocity=1.0),
      ).with_mimic(@urdf.JointMimic::new("j1", multiplier=-2.0, offset=0.5)),
    ])
  let q = Map([])
  q.set("j1", 1.0)
  let poses = robot.forward_kinematics(joint_positions=q)
  let link2 = poses.get("link2").unwrap()
  let angle = -0.5
  assert_true(
    mate_near_vec(
      link2.apply_dir((1.0, 0.0, 0.0)),
      (@math.cos(angle), @math.sin(angle), 0.0),
    ),

    //
  )
}

///|
test "link world origins returns origins" {
  let robot = empty_robot()
    .add_link(@urdf.Link::new("base"))
    .add_link(@urdf.Link::new("arm"))
    .add_joint(
      @urdf.Joint::fixed(
        "j",
        parent="base",
        child="arm",
        origin=@urdf.Origin::from_mm_deg(z=100.0),
      ),
    )
  let origins = robot.link_world_origins()
  assert_true(mate_near(origins.get("arm").unwrap().xyz.2, 0.1))
}

///|
test "forward kinematics resolves chained signed multi-stage gearbox mimics" {
  // Stage 1: planetary (+1/4), Stage 2: cycloidal (-1/11), Stage 3: harmonic (-1/30).
  // Net ratio = (1/4) * (-1/11) * (-1/30) = +1/1320.
  let robot = empty_robot()
    .add_links([
      @urdf.Link::new("casing"),
      @urdf.Link::new("motor"),
      @urdf.Link::new("stage1_out"),
      @urdf.Link::new("stage2_out"),
      @urdf.Link::new("stage3_out"),
    ])
    .add_joints([
      @urdf.Joint::continuous("motor_j", parent="casing", child="motor"),
      @urdf.Joint::continuous("stage1_j", parent="casing", child="stage1_out").with_mimic(
        @urdf.JointMimic::new("motor_j", multiplier=0.25),
      ),
      @urdf.Joint::continuous("stage2_j", parent="casing", child="stage2_out").with_mimic(
        @urdf.JointMimic::new("stage1_j", multiplier=-1.0 / 11.0),
      ),
      @urdf.Joint::continuous("stage3_j", parent="casing", child="stage3_out").with_mimic(
        @urdf.JointMimic::new("stage2_j", multiplier=-1.0 / 30.0),
      ),
    ])
  let q = Map([])
  // Drive motor 1320 * (pi/2) rad so stage3 rotates +pi/2 rad (+90 deg).
  q.set("motor_j", 1320.0 * @math.PI / 2.0)
  let poses = robot.forward_kinematics(joint_positions=q)
  let out3 = poses.get("stage3_out").unwrap()
  assert_true(mate_near_vec(out3.apply_dir((1.0, 0.0, 0.0)), (0.0, 1.0, 0.0)))
}
