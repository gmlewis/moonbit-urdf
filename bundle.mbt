///|
/// Multi-file ROS package bundle export.

///|
/// A mesh file to embed in the bundle, addressed by its bundle-relative path.
pub(all) struct MeshAsset {
  /// Path of the mesh relative to the bundle root (e.g. `"meshes/link.stl"`).
  rel_path : String
  /// Raw file contents written verbatim to `rel_path` when the bundle is exported.
  bytes : Bytes
}

///|
/// A complete ROS 2 package bundle: the robot model plus mesh assets and the
/// options for the companion MJCF file. Build one with `UrdfBundle::new`,
/// attach meshes with `add_mesh_bytes`/`add_mesh_text`, and export with
/// `write_to_dir`.
pub(all) struct UrdfBundle {
  /// ROS package name written to `package.xml` and used as the URDF file name.
  package_name : String
  /// The robot model to export.
  robot : Robot
  /// Mesh assets to copy into the bundle, in insertion order.
  meshes : Array[MeshAsset]
  /// Simulation options for `mjcf/<robot>.xml`; `None` uses legacy defaults.
  mjcf_options : MjcfOptions?
}

///|
/// Creates an empty bundle for `robot` under `package_name`. The mesh list
/// starts empty and `mjcf_options` is `None` (legacy MJCF defaults); add
/// meshes with `add_mesh_bytes`/`add_mesh_text` and set MJCF options with
/// `with_mjcf_options`.
pub fn UrdfBundle::new(package_name : String, robot : Robot) -> UrdfBundle {
  { package_name, robot, meshes: [], mjcf_options: None, }
}

///|
/// Sets the MJCF simulation options written alongside the URDF.
pub fn UrdfBundle::with_mjcf_options(
  self : UrdfBundle,
  options : MjcfOptions,
) -> UrdfBundle {
  { ..self, mjcf_options: Some(options), }
}

///|
/// Returns a copy of the bundle with `bytes` added as a mesh asset at
/// `rel_path` (relative to the bundle root). Existing meshes are preserved;
/// no validation of the path or mesh contents is performed.
pub fn UrdfBundle::add_mesh_bytes(
  self : UrdfBundle,
  rel_path : String,
  bytes : Bytes,
) -> UrdfBundle {
  let meshes = self.meshes.copy()
  meshes.push({ rel_path, bytes, })

  //
  { ..self, meshes, }
}

///|
/// Like `add_mesh_bytes`, but takes the mesh file contents as a UTF-8 string
/// (useful for ASCII STL or DAE) and encodes them before storing.
pub fn UrdfBundle::add_mesh_text(
  self : UrdfBundle,
  rel_path : String,
  text : String,
) -> UrdfBundle {
  self.add_mesh_bytes(rel_path, @encoding/utf8.encode(text))
}

///|
/// Generates a standard ROS 2 `package.xml`.
pub fn UrdfBundle::package_xml(
  self : UrdfBundle,
  version~ : String = "0.1.0",
  description~ : String = "",
  maintainer~ : String = "gmlewis",
  email~ : String = "gmlewis@users.noreply.github.com",
  license~ : String = "Apache-2.0",
) -> String {
  let sb = StringBuilder()
  sb.write_string("<?xml version=\"1.0\"?>\n")
  sb.write_string("<package format=\"3\">\n")
  sb.write_string("  <name>" + xml_escape(self.package_name) + "</name>\n")
  sb.write_string("  <version>" + xml_escape(version) + "</version>\n")
  sb.write_string(
    "  <description>" + xml_escape(description) + "</description>\n",
  )
  sb.write_string(
    "  <maintainer email=\"" +
    xml_escape(email) +
    "\">" +
    xml_escape(maintainer) +
    "</maintainer>\n",
  )
  sb.write_string("  <license>" + xml_escape(license) + "</license>\n")
  sb.write_string("  <buildtool_depend>ament_cmake</buildtool_depend>\n")
  sb.write_string("  <export>\n")
  sb.write_string("    <build_type>ament_cmake</build_type>\n")
  sb.write_string("  </export>\n")
  sb.write_string("</package>\n")

  //
  sb.to_string()
}

///|
fn dir_of(path : String) -> String {
  match path.rev_find("/") {
    Some(idx) if idx > 0 => String::unsafe_substring(path, start=0, end=idx)
    _ => ""
  }
}

///|
/// Writes `package.xml`, `urdf/<robot>.urdf`, and every mesh asset to
/// `out_dir`, creating parent directories as needed.
pub async fn UrdfBundle::write_to_dir(
  self : UrdfBundle,
  out_dir : String,
  checked~ : Bool = true,
) -> Unit {
  @fs.mkdir(out_dir, recursive=true, allow_exist=true)
  let urdf_dir = out_dir + "/urdf"
  @fs.mkdir(urdf_dir, recursive=true, allow_exist=true)
  let urdf_path = urdf_dir + "/" + self.robot.name + ".urdf"
  self.robot.write_urdf_file(Some(urdf_path), checked~)

  //
  // MuJoCo MJCF alongside the URDF. The meshes live in <bundle>/meshes, and
  // the MJCF lives in <bundle>/mjcf, hence the "../meshes" meshdir.
  let mjcf_dir = out_dir + "/mjcf"
  @fs.mkdir(mjcf_dir, recursive=true, allow_exist=true)
  let mjcf_path = mjcf_dir + "/" + self.robot.name + ".xml"
  let mjcf = match self.mjcf_options {
    Some(options) => self.robot.to_mjcf_with_options(options)
    None => self.robot.to_mjcf_string(mesh_dir="../meshes")
  }
  write_text_file(mjcf, Some(mjcf_path))

  // Write package.xml.
  let package_path = out_dir + "/package.xml"
  write_text_file(self.package_xml(), Some(package_path))

  // Write mesh assets.
  for mesh in self.meshes {
    let parent = dir_of(mesh.rel_path)
    if parent != "" {
      @fs.mkdir(out_dir + "/" + parent, recursive=true, allow_exist=true)
    }
    @fs.write_file(
      out_dir + "/" + mesh.rel_path,
      mesh.bytes,
      permission=0o644,
      create_mode=@fs.CreateMode::CreateOrTruncate,
    )
  }
}
