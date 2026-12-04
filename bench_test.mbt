///|
// Benchmarks (run via `moon bench --release --target native`).
//
// The chains are generated in-code so the file is self-contained and the
// benchmark inputs are reproducible. Setup cost is intentionally excluded
// from the timed section.

///|
fn bench_chain_xml(n : Int32) -> String {
  let sb = StringBuilder()
  sb.write_string("<robot name=\"bench\">\n")
  for i in 0..<n {
    sb.write_string(
      "  <link name=\"link_\{i}\"><inertial><origin xyz=\"0 0 0\" rpy=\"0 0 0\"/><mass value=\"1\"/><inertia ixx=\"0.1\" ixy=\"0\" ixz=\"0\" iyy=\"0.1\" iyz=\"0\" izz=\"0.1\"/></inertial></link>\n",
    )
    if i > 0 {
      sb.write_string(
        "  <joint name=\"joint_\{i}\" type=\"revolute\"><parent link=\"link_\{i - 1}\"/><child link=\"link_\{i}\"/><axis xyz=\"0 0 1\"/><limit lower=\"-1.5\" upper=\"1.5\" effort=\"10\" velocity=\"2\"/></joint>\n",
      )
    }
  }
  sb.write_string("</robot>\n")
  sb.to_string()
}

///|
fn bench_chain_xml_reversed(n : Int32) -> String {
  let sb = StringBuilder()
  sb.write_string("<robot name=\"bench\">\n")
  for i in 0..<n {
    sb.write_string(
      "  <link name=\"link_\{i}\"><inertial><origin xyz=\"0 0 0\" rpy=\"0 0 0\"/><mass value=\"1\"/><inertia ixx=\"0.1\" ixy=\"0\" ixz=\"0\" iyy=\"0.1\" iyz=\"0\" izz=\"0.1\"/></inertial></link>\n",
    )
  }
  for k in 1..<=(n - 1) {
    let i = n - k
    sb.write_string(
      "  <joint name=\"joint_\{i}\" type=\"revolute\"><parent link=\"link_\{i - 1}\"/><child link=\"link_\{i}\"/><axis xyz=\"0 0 1\"/><limit lower=\"-1.5\" upper=\"1.5\" effort=\"10\" velocity=\"2\"/></joint>\n",
    )
  }
  sb.write_string("</robot>\n")
  sb.to_string()
}

///|
fn bench_robot_reversed(n : Int32) -> @urdf.Robot {
  let parsed = match
    @urdf.parse_urdf_from_string_result(bench_chain_xml_reversed(n)) {
    @urdf.ParseUrdfResult::Ok(robot) => robot
    @urdf.ParseUrdfResult::Err(info) =>
      abort("bench fixture parse failed: " + info.message)
  }

  //
  parsed
}

///|
fn bench_robot(n : Int32) -> @urdf.Robot {
  let parsed = match @urdf.parse_urdf_from_string_result(bench_chain_xml(n)) {
    @urdf.ParseUrdfResult::Ok(robot) => robot
    @urdf.ParseUrdfResult::Err(info) =>
      abort("bench fixture parse failed: " + info.message)
  }

  //
  parsed
}

///|
test "bench parse/100" (b : @bench.T) {
  let xml = bench_chain_xml(100)
  b.bench(fn() {
    b.keep(
      match @urdf.parse_urdf_from_string_result(xml) {
        @urdf.ParseUrdfResult::Ok(r) => r.links.length()
        @urdf.ParseUrdfResult::Err(_) => -1
      },
    )
  })
}

///|
test "bench parse/1000" (b : @bench.T) {
  let xml = bench_chain_xml(1000)
  b.bench(fn() {
    b.keep(
      match @urdf.parse_urdf_from_string_result(xml) {
        @urdf.ParseUrdfResult::Ok(r) => r.links.length()
        @urdf.ParseUrdfResult::Err(_) => -1
      },
    )
  })
}

///|
test "bench diagnostics/1000" (b : @bench.T) {
  let robot = bench_robot(1000)
  b.bench(fn() { b.keep(robot.diagnostics().length()) })
}

///|
test "bench forward_kinematics/1000" (b : @bench.T) {
  let robot = bench_robot(1000)
  b.bench(fn() { b.keep(robot.forward_kinematics().length()) })
}

///|
test "bench forward_kinematics/1000-reversed" (b : @bench.T) {
  let robot = bench_robot_reversed(1000)
  b.bench(fn() { b.keep(robot.forward_kinematics().length()) })
}

///|
test "bench to_mjcf/1000" (b : @bench.T) {
  let robot = bench_robot(1000)
  let options = @urdf.MjcfOptions::new()
  b.bench(fn() { b.keep(robot.to_mjcf_with_options(options).length()) })
}
