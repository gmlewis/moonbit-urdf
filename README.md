# gmlewis/urdf (MoonBit)

![moonbit step mascot](assets/moonbit-step-mascot.png)

A URDF (Unified Robot Description Format) library for MoonBit: a typed robot
model, a fluent builder DSL, analytical and triangle-mesh inertia math,
mate-connector snapping, forward kinematics, a lossless XML parser,
deterministic serialization, validation diagnostics, and multi-file ROS package
export.

`gmlewis/urdf` reuses the shared mate-connector types from
`gmlewis/step/components/common`, so a connector authored on a component snaps
the same way in the CAD and robotics pipelines. It is the robotics pillar that
the upcoming `gmlewis/cad` package imports alongside `gmlewis/step`.

## Quick start

```moonbit nocheck
let robot = @urdf.Robot::new("demo")
  .add_link(
    @urdf.Link::new("base").with_inertial(
      @urdf.Inertial::from_box_density(
        0.2, 0.1, 0.05, density=@urdf.Density::aluminum_6061(),
      ),
    ).add_visual(
      @urdf.Visual::new(@urdf.Geometry::box(0.2, 0.1, 0.05))
        .with_color("body", @urdf.Rgba::orange()),
    ),
  )
  .add_link(@urdf.Link::new("arm"))
  .add_joint(
    @urdf.Joint::revolute(
      "shoulder",
      parent="base",
      child="arm",
      axis=(0.0, 1.0, 0.0),
      limit=@urdf.JointLimit::new(
        lower=Some(-1.5), upper=Some(1.5), effort=10.0, velocity=2.0,
      ),
    ),
  )

robot.write_urdf(Some("demo.urdf"), checked=true)
```

Round-tripping the model is also exercised by the test suite:

```mbt check
///|
test "serialize and reparse a two-link robot" {
  let robot = @urdf.Robot::new("demo")
    .add_link(@urdf.Link::new("base"))
    .add_link(@urdf.Link::new("arm"))
    .add_joint(
      @urdf.Joint::revolute(
        "shoulder",
        parent="base",
        child="arm",
        axis=(0.0, 0.0, 1.0),
        limit=@urdf.JointLimit::new(
          lower=Some(-1.5),
          upper=Some(1.5),
          effort=10.0,
          velocity=2.0,
        ),
      ),
    )
  let xml = robot.to_urdf_xml()
  inspect(xml.contains("<robot name=\"demo\">"), content="true")
  match @urdf.parse_urdf_from_string_result(xml) {
    @urdf.ParseUrdfResult::Ok(parsed) =>
      inspect(parsed.links.length(), content="2")
    @urdf.ParseUrdfResult::Err(info) =>
      fail(@urdf.format_urdf_parse_error(info))
  }
}
```

### Mate connectors and kinematics

```moonbit nocheck
///|
let hip = @urdf.MateConnector::from_mm_deg("hip", x=100.0, axis=(1.0, 0.0, 0.0))

///|
let leg = @urdf.MateConnector::new("leg_mount")

///|
let joint = @urdf.Joint::from_mates(
  "hip_joint",
  @urdf.JointType::Revolute,
  parent_link="base",
  parent_mate=hip,
  child_link="leg",
  child_mate=leg,
  limit=Some(@urdf.JointLimit::new(effort=20.0, velocity=5.0)),
)

///|
let poses = robot.forward_kinematics(joint_positions={ "hip_joint": 0.5 })
```

Joint axes follow the shared `MatePair::resolve` convention, including the
anti-parallel insertion rule for shaft/bore and plane/plane interfaces, so a
joint points the same way as the CAD-side mate.

### Inertia from CAD meshes

```moonbit nocheck
// triangles is Array[(Vec3, Vec3, Vec3)] in millimeters.

///|
let inertial = @urdf.Inertial::from_triangles_mm(
  triangles,
  density=@urdf.Density::pla(),
)
```

### Lossless parsing

```moonbit nocheck
match @urdf.parse_urdf_from_string_result(xml) {
  @urdf.ParseUrdfResult::Ok(robot) => { /* ... */ }
  @urdf.ParseUrdfResult::Err(info) =>
    println(@urdf.format_urdf_parse_error(info))
}
```

Unknown elements such as `<gazebo>` and `<ros2_control>` are preserved in
`Robot.extra`, `Link.extra`, and `Joint.extra` and survive serialization.

## Pairing with gmlewis/step

`gmlewis/cad` composes parameterized mechanical components and emits STEP,
glTF, and URDF from one model. `gmlewis/step` owns B-Rep/STEP, `gmlewis/urdf`
owns links, joints, inertial properties, mate snapping, forward kinematics, and
ROS package bundles. Mates live in `gmlewis/step/components/common`, which
`gmlewis/urdf` builds on; `gmlewis/cad` imports both.

## Validation

```bash
./test-all.sh                                       # moon fmt, moon info, moon test
moon test -p gmlewis/urdf/scripts/validate-urdf     # validator self-tests
moon run scripts/validate-urdf -- robot.urdf        # structural/physics checks
```

`Robot::diagnostics()` reports topological errors (missing links, multiple
parents, cycles, disconnected roots) and physical warnings (non-positive mass,
non-physical inertia), while `Robot::write_urdf(..., checked=true)` refuses to
write an invalid model.

## API documentation

Doc comments on every public declaration feed hover docs in editors and the
command line:

```bash
moon doc                          # static site into _build/doc/
moon doc --serve                  # ... served locally
moon ide doc 'Robot'              # a type and its methods
moon ide doc 'Robot::new'         # signature + doc for one symbol
moon ide doc ''                   # every symbol in the package
```

`moon info` regenerates `pkg.generated.mbti`, the committed public-API
surface; CI fails on unreviewed changes to it.

## License

Apache-2.0

## Status

The code has been updated to support compiler:

```bash
$ moon version --all
moon 0.1.20261218 (6ec65ea 2026-12-18) ~/.moon/bin/moon
moonc v1.0.0-rc3+59b6157b9 (2026-12-22) ~/.moon/bin/moonc
moonrun 0.1.20261218 (6ec65ea 2026-12-18) ~/.moon/bin/moonrun

```
