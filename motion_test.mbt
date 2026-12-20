///|
fn motion_test_arm_robot() -> @urdf.Robot {
  let limit = @urdf.JointLimit::new(
    effort=10.0,
    velocity=5.0,
    lower=Some(-3.141592653589793),
    upper=Some(3.141592653589793),
  )
  let base = @urdf.Link::new("base")
    .with_inertial(@urdf.Inertial::from_box(0.2, 0.2, 0.1, mass=2.0))
    .add_collision(@urdf.Collision::new(@urdf.Geometry::box(0.2, 0.2, 0.1)))
  let upper = @urdf.Link::new("upper_arm")
    .with_inertial(@urdf.Inertial::from_box(0.3, 0.05, 0.05, mass=0.8))
    .add_collision(@urdf.Collision::new(@urdf.Geometry::box(0.3, 0.05, 0.05)))
  let forearm = @urdf.Link::new("forearm")
    .with_inertial(@urdf.Inertial::from_box(0.2, 0.04, 0.04, mass=0.4))
    .add_collision(@urdf.Collision::new(@urdf.Geometry::box(0.2, 0.04, 0.04)))
  let j1 = @urdf.Joint::revolute(
    "shoulder",
    parent="base",
    child="upper_arm",
    limit~,
    origin=@urdf.Origin::new(xyz=(0.0, 0.0, 0.1), rpy=(0.1, -0.2, 0.3)),
    axis=(0.0, 0.0, 1.0),
  )
  let j2 = @urdf.Joint::revolute(
    "elbow",
    parent="upper_arm",
    child="forearm",
    limit~,
    origin=@urdf.Origin::new(xyz=(0.3, 0.0, 0.0), rpy=(0.0, 0.25, 0.0)),
    axis=(0.0, 1.0, 0.0),
  )

  //
  @urdf.Robot::new("arm_bot")
  .add_link(base)
  .add_link(upper)
  .add_link(forearm)
  .add_joint(j1)
  .add_joint(j2)
}

///|
fn motion_approx(a : Double, b : Double, tol~ : Double = 1.0e-6) -> Bool {
  (a - b).abs() <= tol
}

///|
fn motion_approx_v3(
  a : (Double, Double, Double),
  b : (Double, Double, Double),
  tol~ : Double = 1.0e-5,
) -> Bool {
  motion_approx(a.0, b.0, tol~) &&
  motion_approx(a.1, b.1, tol~) &&
  motion_approx(a.2, b.2, tol~)
}

///|
test "evaluate_motion samples FK across clip duration and reverse" {
  let robot = motion_test_arm_robot()
  let clip = @step_common.MotionClip::from_joints(
    name="sweep",
    duration_s=1.0,
    fps=4,
    fn(t) { Map([("shoulder", t * @math.PI / 2.0), ("elbow", t * 0.5)]) },
  )

  // Forward evaluation should emit sample_count() = 5 frames over [0, 1].
  let frames = robot.evaluate_motion(clip)
  assert_eq(frames.length(), 5)
  assert_true(motion_approx(frames[0].0, 0.0))
  assert_true(motion_approx(frames[4].0, 1.0))

  // Compare final frame against direct FK at t = 1.0.
  let expected_end = robot.forward_kinematics(
    joint_positions=Map([("shoulder", @math.PI / 2.0), ("elbow", 0.5)]),
  )
  let got_end = frames[4].1.get("forearm").unwrap()
  let exp_end = expected_end.get("forearm").unwrap()
  assert_true(motion_approx_v3(got_end.trans, exp_end.trans))

  // Reversed evaluation swaps start and end poses.
  let rev_frames = robot.evaluate_motion(clip, reversed=true)
  assert_eq(rev_frames.length(), 5)
  let rev_start = rev_frames[0].1.get("forearm").unwrap()
  assert_true(motion_approx_v3(rev_start.trans, exp_end.trans))
}

///|
test "sample_motion_qpos extracts ordered joint vectors with zero defaults" {
  let robot = motion_test_arm_robot()
  let clip = @step_common.MotionClip::from_joints(
    name="wave",
    duration_s=2.0,
    fps=2,
    fn(t) { Map([("shoulder", t * 0.5)]) },
  )
  let rows = robot.sample_motion_qpos(clip, ["elbow", "shoulder", "missing"])
  assert_eq(rows.length(), 5)
  assert_true(motion_approx(rows[0].0, 0.0))
  assert_true(motion_approx(rows[0].1[0], 0.0))
  assert_true(motion_approx(rows[0].1[1], 0.0))
  assert_true(motion_approx(rows[0].1[2], 0.0))
  assert_true(motion_approx(rows[4].0, 2.0))
  assert_true(motion_approx(rows[4].1[0], 0.0))
  assert_true(motion_approx(rows[4].1[1], 1.0))
  assert_true(motion_approx(rows[4].1[2], 0.0))
}

///|
test "motion_to_part_clip maps rest world points to exact FK animated points" {
  let robot = motion_test_arm_robot()
  let base_q = Map([("shoulder", 0.2), ("elbow", -0.15)])
  let clip = @step_common.MotionClip::from_joints(
    name="reach",
    label="Reach Forward",
    duration_s=1.0,
    fps=10,
    fn(t) { Map([("shoulder", 0.2 + t * 0.9), ("elbow", -0.15 + t * 0.7)]) },
  )
  let prefixes = Map([("forearm", "link_forearm_")])
  let part_clip = robot.motion_to_part_clip(
    clip,
    base_joint_positions=base_q,
    link_target_prefixes=prefixes,
    match_mode=@step_common.MotionMatchMode::Prefix,
  )
  assert_eq(part_clip.name(), "reach")

  // Verify exact 3D point mapping for both links at t = 0.7 s.
  let t = 0.7
  let sample = part_clip.evaluate(t)
  assert_eq(sample.parts.length(), 2)
  assert_true(
    motion_approx(sample.joints.get("shoulder").unwrap(), 0.2 + t * 0.9),
  )

  //
  let rest_fk = robot.forward_kinematics(joint_positions=base_q)
  let cur_fk = robot.forward_kinematics(joint_positions=sample.joints)

  // Check forearm part transform (uses custom prefix and Prefix match mode).
  let forearm_part = sample.parts[1]
  assert_eq(forearm_part.target, "link_forearm_")
  assert_eq(forearm_part.match_mode, @step_common.MotionMatchMode::Prefix)
  assert_eq(forearm_part.pivot_mode, @step_common.MotionPivotMode::World)

  // Pick an arbitrary 3D point x in rest world frame (meters) and compare
  // viewer formula `p0 + q*(x - p0) + d_trans` against `cur_fk(rest_fk^-1(x))`.
  let x_m = (0.37, -0.12, 0.29)
  let x_mm = (x_m.0 * 1000.0, x_m.1 * 1000.0, x_m.2 * 1000.0)
  let p0 = forearm_part.pivot_mm
  let rel = (x_mm.0 - p0.0, x_mm.1 - p0.1, x_mm.2 - p0.2)
  let rot_rel = forearm_part.rotation.rotate_vec(rel)
  let d = forearm_part.translation_mm
  let animated_mm = (
    p0.0 + rot_rel.0 + d.0,
    p0.1 + rot_rel.1 + d.1,
    p0.2 + rot_rel.2 + d.2,
  )

  //
  let rest_t = rest_fk.get("forearm").unwrap()
  let cur_t = cur_fk.get("forearm").unwrap()
  let expected_m = cur_t.apply_point(rest_t.inverse().apply_point(x_m))
  let expected_mm = (
    expected_m.0 * 1000.0,
    expected_m.1 * 1000.0,
    expected_m.2 * 1000.0,
  )
  assert_true(motion_approx_v3(animated_mm, expected_mm, tol=1.0e-4))

  // Also verify reversed playback does not double-reverse.
  let rev_at_0 = part_clip.evaluate(0.0, reversed=true)
  let fwd_at_1 = part_clip.evaluate(1.0)
  assert_true(
    motion_approx(
      rev_at_0.joints.get("shoulder").unwrap(),
      fwd_at_1.joints.get("shoulder").unwrap(),
    ),
  )
}

///|
test "mjcf with_motion_keyframes emits sorted named key elements" {
  let robot = motion_test_arm_robot()
  let clip = @step_common.MotionClip::from_joints(
    name="curl",
    duration_s=2.0,
    fps=10,
    fn(t) { Map([("shoulder", 0.25 + t * 0.5), ("elbow", -0.5 + t * 0.25)]) },
  )
  let opts = @urdf.MjcfOptions::new(
      home_qpos=Map([("shoulder", 0.0), ("elbow", 0.0)]),
      root_z_m=Some(0.5),
    )
    .with_keyframe("z_custom", Map([("shoulder", 1.0)]))
    .with_motion_keyframes([clip])
  let xml = robot.to_mjcf_with_options(opts)
  assert_true(xml.contains("<keyframe>"))
  assert_true(xml.contains("<key name=\"home\" qpos=\"0 0 0.5 1 0 0 0 0 0\"/>"))
  assert_true(
    xml.contains("<key name=\"curl_mid\" qpos=\"0 0 0.5 1 0 0 0 0.75 -0.25\"/>"),
  )
  assert_true(
    xml.contains(
      "<key name=\"curl_start\" qpos=\"0 0 0.5 1 0 0 0 0.25 -0.5\"/>",
    ),
  )
  assert_true(
    xml.contains("<key name=\"z_custom\" qpos=\"0 0 0.5 1 0 0 0 1 0\"/>"),
  )

  // Verify deterministic lexicographical order after home: curl_mid < curl_start < z_custom.
  let i_home = xml.find("name=\"home\"").unwrap()
  let i_mid = xml.find("name=\"curl_mid\"").unwrap()
  let i_start = xml.find("name=\"curl_start\"").unwrap()
  let i_custom = xml.find("name=\"z_custom\"").unwrap()
  assert_true(i_home < i_mid)
  assert_true(i_mid < i_start)
  assert_true(i_start < i_custom)
}

///|
async test "bundle with_motions includes motions.json in files and write_to_dir" {
  let robot = motion_test_arm_robot()
  let clip = @step_common.MotionClip::from_joints(
    name="nod",
    duration_s=1.0,
    fps=4,
    fn(t) { Map([("shoulder", t)]) },
  )
  let part_clip = robot.motion_to_part_clip(clip)
  let json = @step_common.motions_to_json(robot.name, [part_clip])
  let bundle = @urdf.UrdfBundle::new("arm_pkg", robot).with_motions(json)
  assert_eq(bundle.motions_json(), Some(json))

  // Check in-memory files() includes motions.json.
  let files = bundle.files()
  let mut found = false
  for entry in files {
    if entry.0 == "motions.json" {
      found = true
    }
  }
  assert_true(found)

  // Check write_to_dir writes motions.json to disk.
  let dir = @fs.tmpdir(prefix="urdf-motion-bundle-")
  defer @fs.rmdir(dir, recursive=true)
  bundle.write_to_dir(dir)
  assert_true(@fs.exists(dir + "/motions.json"))
  let written = @fs.read_file(dir + "/motions.json").text()
  assert_eq(written, json)
}
