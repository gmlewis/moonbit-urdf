///|
/// Motion clip evaluation and forward-kinematics conversion helpers.

///|
/// Re-exported canonical kinematic animation clip type from
/// `gmlewis/step/components/common`.
pub type MotionClip = @step_common.MotionClip

///|
/// Re-exported canonical motion sample type containing per-part rigid
/// transforms and named scalar joint positions.
pub type MotionSample = @step_common.MotionSample

///|
/// Re-exported canonical rigid part transform type expressed in millimeters.
pub type MotionPartTransform = @step_common.MotionPartTransform

///|
/// Re-exported canonical target-matching strategy for `MotionPartTransform`.
pub type MotionMatchMode = @step_common.MotionMatchMode

///|
/// Re-exported canonical pivot coordinate frame selector for
/// `MotionPartTransform`.
pub type MotionPivotMode = @step_common.MotionPivotMode

///|
/// Re-exported unit quaternion type `(x, y, z, w)` from
/// `gmlewis/step/components/common`.
pub type Quat = @step_common.Quat

///|
fn motion_sample_timestamps(clip : @step_common.MotionClip) -> Array[Double] {
  let n = clip.sample_count()
  let d = clip.duration_s()
  if n <= 1 || d <= 0.0 {
    return [0.0]
  }

  //
  let out : Array[Double] = []
  let denom = (n - 1).to_double()
  for i in 0..<n {
    out.push(d * i.to_double() / denom)
  }

  //
  out
}

///|
fn to_step_matrix(m : Matrix3x3) -> @step_cad.Matrix3x3 {
  {
    m00: m.m00,
    m01: m.m01,
    m02: m.m02,
    m10: m.m10,
    m11: m.m11,
    m12: m.m12,
    m20: m.m20,
    m21: m.m21,
    m22: m.m22,
  }
}

///|
/// Samples `clip` at its `sample_count()` evenly spaced timestamps across
/// `[0.0, clip.duration_s()]` and runs `self.forward_kinematics` at each step.
///
/// Returns `(time_s, link_transforms)` pairs where each transform is in meters
/// in the robot's world frame. When `reversed` is true and `clip.reversible()`
/// is true, the clip is sampled in reverse playback order.
pub fn Robot::evaluate_motion(
  self : Robot,
  clip : @step_common.MotionClip,
  reversed~ : Bool = false,
) -> Array[(Double, Map[String, Transform])] {
  let times = motion_sample_timestamps(clip)
  let out : Array[(Double, Map[String, Transform])] = []

  //
  for t in times {
    let sample = clip.evaluate(t, reversed~)
    let poses = self.forward_kinematics(joint_positions=sample.joints)
    out.push((t, poses))
  }

  //
  out
}

///|
/// Samples `clip` at its `sample_count()` timestamps and extracts scalar joint
/// positions in `joint_order`, defaulting any joint absent from a sample to
/// `0.0` (radians for revolute/continuous joints, meters for prismatic joints).
///
/// Returns `(time_s, qpos_values)` pairs ready for trajectory playback or
/// MuJoCo/ROS export.
pub fn Robot::sample_motion_qpos(
  _self : Robot,
  clip : @step_common.MotionClip,
  joint_order : Array[String],
  reversed~ : Bool = false,
) -> Array[(Double, Array[Double])] {
  let times = motion_sample_timestamps(clip)
  let out : Array[(Double, Array[Double])] = []

  //
  for t in times {
    let sample = clip.evaluate(t, reversed~)
    let row = joint_order.map(fn(name) {
      sample.joints.get(name).unwrap_or(0.0)
    })
    out.push((t, row))
  }

  //
  out
}

///|
/// Converts a joint-space `MotionClip` into a combined part-and-joint
/// `MotionClip` by evaluating `self.forward_kinematics` at every sample time.
///
/// Rest link poses are computed once from `base_joint_positions` (meters/radians).
/// For each non-root link, the rigid delta from rest pose `(R0, p0)` to animated
/// pose `(R1, p1)` is encoded as a world-frame `MotionPartTransform` in
/// millimeters:
///
/// - `pivot_mm = p0 * 1000.0` (`MotionPivotMode::World`)
/// - `rotation = Quat::from_matrix(R1 * R0^T)`
/// - `translation_mm = (p1 - p0) * 1000.0`
///
/// Any existing `sample.parts` and all `sample.joints` are preserved. Use
/// `link_target_prefixes` to map URDF link names to STEP/mesh body name tokens,
/// and `match_mode` (default `Contains`) to control viewer target matching.
pub fn Robot::motion_to_part_clip(
  self : Robot,
  clip : @step_common.MotionClip,
  base_joint_positions~ : Map[String, Double] = Map([]),
  link_target_prefixes~ : Map[String, String] = Map([]),
  match_mode~ : @step_common.MotionMatchMode = @step_common.MotionMatchMode::Contains,
) -> @step_common.MotionClip {
  let base_q = base_joint_positions.copy()
  let prefixes = link_target_prefixes.copy()
  let rest_fk = self.forward_kinematics(joint_positions=base_q)

  // Identify non-root links in deterministic robot link order.
  let child_names : Map[String, Unit] = Map([])
  for joint in self.joints {
    child_names.set(joint.child, ())
  }
  let moving_links : Array[String] = []
  for link in self.links {
    if child_names.contains(link.name) && rest_fk.contains(link.name) {
      moving_links.push(link.name)
    }
  }

  //
  @step_common.MotionClip::new(
    name=clip.name(),
    label=clip.label(),
    description=clip.description(),
    duration_s=clip.duration_s(),
    fps=clip.fps(),
    default_loop=clip.default_loop(),
    reversible=clip.reversible(),
    supports_exploded=clip.supports_exploded(),
    tags=clip.tags(),
    fn(ctx) {
      // `ctx.time_s` already incorporates outer reverse/loop mapping.
      let sample = clip.evaluate(ctx.time_s)
      let merged_joints = base_q.copy()
      for k, v in sample.joints {
        merged_joints.set(k, v)
      }

      //
      let cur_fk = self.forward_kinematics(joint_positions=merged_joints)
      let parts = sample.parts.copy()

      //
      for link_name in moving_links {
        match (rest_fk.get(link_name), cur_fk.get(link_name)) {
          (Some(rest), Some(cur)) => {
            let r_delta = cur.rot.mul(rest.rot.transpose())
            let rot = @step_common.Quat::from_matrix(to_step_matrix(r_delta))
            let p0 = rest.trans
            let p1 = cur.trans
            let pivot_mm = (p0.0 * 1000.0, p0.1 * 1000.0, p0.2 * 1000.0)
            let translation_mm = (
              (p1.0 - p0.0) * 1000.0,
              (p1.1 - p0.1) * 1000.0,
              (p1.2 - p0.2) * 1000.0,
            )
            let target = prefixes.get(link_name).unwrap_or(link_name)
            parts.push(
              @step_common.MotionPartTransform::new(
                target,
                match_mode~,
                pivot_mm~,
                pivot_mode=@step_common.MotionPivotMode::World,
                translation_mm~,
                rotation=rot,
              ),
            )
          }
          _ => ()
        }
      }

      //
      { parts, joints: sample.joints, }
    },
  )
}
