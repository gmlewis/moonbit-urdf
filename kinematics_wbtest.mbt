///|
fn assert_fk_matches_scan(robot : Robot, q : Map[String, Double]) -> Unit raise {
  let old = forward_kinematics_scan(robot, q)
  let new = robot.forward_kinematics(joint_positions=q)
  let old_order : Array[String] = []
  let new_order : Array[String] = []
  for name, _ in old {
    old_order.push(name)
  }
  for name, _ in new {
    new_order.push(name)
  }
  assert_eq(old_order, new_order)
  for name, pose in old {
    assert_eq(pose, new.get(name).unwrap())
  }
}

///|
test "Forward kinematics reversed chain, chained mimics and root order" {
  let mut robot = Robot::new("chain")
  for i in 0..<65 {
    robot = robot.add_link(Link::new("l\{i}"))
  }
  robot = robot.add_link(Link::new("isolated"))
  for k in 0..<64 {
    let i = 63 - k
    let j = Joint::revolute(
      "j\{i}",
      parent="l\{i}",
      child="l\{i+1}",
      origin=Origin::new(xyz=(0.01, 0.0, 0.0)),
      limit=JointLimit::new(effort=1.0, velocity=1.0),
    )
    robot = robot.add_joint(
      if i == 0 {
        j
      } else {
        j.mimic_joint("j\{i - 1}", multiplier=0.5, offset=0.001)
      },
    )
  }
  assert_fk_matches_scan(robot, Map([("j0", 0.75)]))
}

///|
test "Forward kinematics preserves fallback for competing parents and unresolved mimics" {
  let robot = Robot::new("ambiguous")
    .add_links([Link::new("a"), Link::new("b"), Link::new("c")])
    .add_joints([
      Joint::fixed(
        "j1",
        parent="a",
        child="c",
        origin=Origin::new(xyz=(1.0, 0.0, 0.0)),
      ),
      Joint::fixed(
        "j2",
        parent="b",
        child="c",
        origin=Origin::new(xyz=(2.0, 0.0, 0.0)),
      ),
    ])
  let extra = Array::makei(20, i => {
    Joint::fixed("extra\{i}", parent="a", child="extra\{i}")
  })
  let ambiguous = robot.add_joints(extra)
  let poses = ambiguous.forward_kinematics()
  assert_eq(poses.get("c").unwrap().trans, (1.0, 0.0, 0.0))
  assert_fk_matches_scan(ambiguous, Map([]))
  let cycle = Robot::new("unresolved")
    .add_links([Link::new("a"), Link::new("b"), Link::new("c")])
    .add_joints([
      Joint::revolute(
        "j1",
        parent="a",
        child="b",
        limit=JointLimit::new(effort=1.0, velocity=1.0),
      ).mimic_joint("j2"),
      Joint::revolute(
        "j2",
        parent="b",
        child="c",
        limit=JointLimit::new(effort=1.0, velocity=1.0),
      ).mimic_joint("j1"),
    ])
  assert_fk_matches_scan(cycle.add_joints(extra), Map([("j1", 9.0)]))
}

///|
test "a reachable link keeps its origin when its mimic driver is missing" {
  // Sixteen fixed joints and the slide take the indexed path.
  let links = Array::makei(16, i => Link::new("pad\{i}"))
  let joints = Array::makei(16, i => {
    Joint::fixed("fixed\{i}", parent="base", child="pad\{i}")
  })
  let slide = Joint::prismatic(
    "slide",
    parent="base",
    child="tool",
    origin=Origin::new(xyz=(1.0, 2.0, 3.0)),
    axis=(0.0, 1.0, 0.0),
    limit=JointLimit::new(effort=1.0, velocity=1.0),
  ).mimic_joint("missing", multiplier=2.0, offset=4.0)
  let robot = Robot::new("missing_driver")
    .add_links([Link::new("base"), Link::new("tool")])
    .add_links(links)
    .add_joints(joints)
    .add_joint(slide)
  let q = Map([("slide", 9.0)])
  let poses = robot.forward_kinematics(joint_positions=q)
  assert_eq(poses.get("tool").unwrap().trans, (1.0, 2.0, 3.0))
  assert_fk_matches_scan(robot, q)
}

///|
test "kinematics matches the scan on interleaved trees and unresolved components" {
  for seed in 0..<48 {
    let links = Array::makei(34, i => Link::new("l\{i}"))
    let joints = Array::makei(31, k => {
      // Multiplication by 11 permutes all 31 input positions.
      let i = (11 * k + seed) % 31 + 1
      let parent = if i % 9 == 0 { "missing" } else { "l\{(i - 1) / 2}" }
      let j = Joint::prismatic(
        "j\{i}",
        parent~,
        child="l\{i}",
        axis=(0.0, 1.0, 0.0),
        limit=JointLimit::new(effort=1.0, velocity=1.0),
      )
      if i % 3 != 1 {
        j.mimic_joint("j\{i - 1}", multiplier=0.5, offset=0.01)
      } else {
        j
      }
    })
    let robot = Robot::new("branches").add_links(links).add_joints(joints)
    assert_fk_matches_scan(robot, Map([("j1", 0.5), ("j4", 0.3)]))
  }
}
