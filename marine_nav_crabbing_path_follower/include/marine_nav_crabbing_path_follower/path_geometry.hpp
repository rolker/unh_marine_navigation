#ifndef MARINE_NAV_CRABBING_PATH_FOLLOWER__PATH_GEOMETRY_HPP_
#define MARINE_NAV_CRABBING_PATH_FOLLOWER__PATH_GEOMETRY_HPP_

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"

namespace marine_nav_crabbing_path_follower
{

/// Slew `current` toward `target`, advancing by at most `max_step`. A
/// non-positive `max_step` disables limiting (returns `target` unchanged), so a
/// zero rate is a clean "off". Used to rate-limit the cross-track error fed to
/// the cross-track PID (#66): a discontinuous reference step — a planner replan
/// or the avoidance decorator reshaping the line under the boat — is ramped in
/// instead of kicking the controller into an over-correction, while genuine
/// lateral drift (far slower than a sane rate) passes through untouched.
inline double slewToward(double current, double target, double max_step)
{
  if (!(max_step > 0.0)) {
    return target;
  }
  const double delta = target - current;
  return current + std::clamp(delta, -max_step, max_step);
}

/// Stateful slew-limit of the value (a cross-track error) fed to the PID (#66).
/// Holds `slewed`/`initialized` across control cycles. Branches, in order:
///   - first call after construction or a PID reset (`initialized` false): seed
///     to `raw` and pass it through (snap, don't ramp), so a post-gap resume
///     starts from the current error rather than a stale one;
///   - `rate <= 0`: limiting disabled — pass `raw` through (the historical
///     default); the held value is kept in step with `raw` (re-seeded), so a
///     later enable (rate 0 -> >0) starts cleanly from the current error;
///   - `dt_s <= 0` (a zero / duplicate-stamp cycle): HOLD the previous slewed
///     value — a replan landing on a zero-dt cycle must not leak the raw jump
///     through and defeat the limiter;
///   - otherwise: ramp `slewed` toward `raw` by at most `rate * dt_s`.
/// Returns the (possibly slewed) value to feed the controller.
inline double slewLimitError(
  double & slewed, bool & initialized, double raw, double rate, double dt_s)
{
  if (initialized && rate > 0.0) {
    if (dt_s > 0.0) {
      slewed = slewToward(slewed, raw, rate * dt_s);
    }
    return slewed;
  }
  slewed = raw;
  initialized = true;
  return raw;
}

/// Walk `lookahead` metres forward along a piecewise-linear path and return the
/// point reached — the pure-pursuit "look-ahead point".
///
/// The walk starts `start_offset` metres into segment `start_seg` (i.e. the
/// vehicle's projection onto that segment) and advances **forward only**. If the
/// look-ahead distance runs past the end of the path, the final path point (the
/// goal) is returned, so the follower converges onto the goal instead of
/// over-running it. Degenerate inputs (empty path, single point, out-of-range
/// start) return a sensible point rather than reading out of bounds.
inline geometry_msgs::msg::Point lookaheadPoint(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses,
  int start_seg, double start_offset, double lookahead)
{
  geometry_msgs::msg::Point p;
  if (poses.empty()) {
    return p;
  }
  const int last = static_cast<int>(poses.size()) - 1;
  if (last == 0) {
    return poses[0].pose.position;
  }
  if (start_seg < 0) {
    start_seg = 0;
  }
  if (start_seg > last - 1) {
    return poses[last].pose.position;
  }

  double remaining = std::max(0.0, lookahead);
  for (int i = start_seg; i < last; ++i) {
    const auto & a = poses[i].pose.position;
    const auto & b = poses[i + 1].pose.position;
    const double seg_len = std::hypot(b.x - a.x, b.y - a.y);
    const double offset = (i == start_seg) ? std::clamp(start_offset, 0.0, seg_len) : 0.0;
    const double avail = seg_len - offset;

    // Last segment, or the look-ahead lands within this segment: interpolate.
    if (remaining <= avail || i == last - 1) {
      const double along = std::min(offset + remaining, seg_len);
      const double f = (seg_len > 1e-9) ? along / seg_len : 0.0;
      p.x = a.x + f * (b.x - a.x);
      p.y = a.y + f * (b.y - a.y);
      p.z = a.z + f * (b.z - a.z);
      return p;
    }
    remaining -= avail;
  }
  return poses[last].pose.position;
}

/// Azimuth (radians, `atan2(dy, dx)`) of the path segment that CONTAINS the
/// pure-pursuit look-ahead point — the path tangent `lookahead` metres ahead.
///
/// Walks the path with the SAME forward-only traversal as `lookaheadPoint`
/// (same `start_seg`/`start_offset`/`lookahead` contract) but returns the
/// azimuth of the segment the look-ahead point lands on rather than the point
/// itself. Used as the follower's `base_heading` so cross-track correction is
/// left solely to the crab PID (no pure-pursuit double-counting; #91).
///
/// If the look-ahead runs past the end of the path — or the start segment is
/// already past the last segment — the FINAL segment's azimuth is returned
/// (mirroring `lookaheadPoint`'s goal-clamp), so overshoot yields the tangent
/// the boat is converging along, not a degenerate value. Only genuinely
/// degenerate inputs return `0.0`: an empty path, a single point (no segment),
/// or an all-coincident / zero-length path (`atan2(0, 0)` is naturally `0.0`).
inline double lookaheadSegmentAzimuth(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses,
  int start_seg, double start_offset, double lookahead)
{
  if (poses.empty()) {
    return 0.0;
  }
  const int last = static_cast<int>(poses.size()) - 1;
  if (last == 0) {
    return 0.0;
  }
  if (start_seg < 0) {
    start_seg = 0;
  }
  if (start_seg > last - 1) {
    const auto & a = poses[last - 1].pose.position;
    const auto & b = poses[last].pose.position;
    return std::atan2(b.y - a.y, b.x - a.x);
  }

  double remaining = std::max(0.0, lookahead);
  for (int i = start_seg; i < last; ++i) {
    const auto & a = poses[i].pose.position;
    const auto & b = poses[i + 1].pose.position;
    const double seg_len = std::hypot(b.x - a.x, b.y - a.y);
    const double offset = (i == start_seg) ? std::clamp(start_offset, 0.0, seg_len) : 0.0;
    const double avail = seg_len - offset;

    // Last segment, or the look-ahead lands within this segment: this is the
    // segment containing the look-ahead point.
    if (remaining <= avail || i == last - 1) {
      return std::atan2(b.y - a.y, b.x - a.x);
    }
    remaining -= avail;
  }
  // Unreachable (the loop always returns on i == last - 1); mirrors the
  // trailing final-segment return of `lookaheadPoint`.
  const auto & a = poses[last - 1].pose.position;
  const auto & b = poses[last].pose.position;
  return std::atan2(b.y - a.y, b.x - a.x);
}

/// Speed-normalize (gain-schedule) the cross-track PID output `crab_angle_deg`.
///
/// The outer cross-track loop has `ė ≈ v·sin(crab_angle) ≈ v·(p·e)`, so its
/// effective gain is proportional to the commanded speed `v` (#76). With fixed
/// PID gains the stability margin shrinks as speed rises, producing a
/// speed-dependent cross-track limit cycle (observed at Lake Massabesic,
/// unh_echoboats_project11#289). Scaling the PID output by
/// `gain_ref_speed / v` cancels that broadband plant gain, holding the
/// closed-loop response constant across speed: the controller behaves as if it
/// were always running at `gain_ref_speed`.
///
/// Contract:
///   - `gain_ref_speed <= 0`: disabled (the default) — returns `crab_angle_deg`
///     unchanged, so there is no behavior change until a platform opts in
///     (mirrors the `lookahead_time = 0` default-off idiom in this package).
///   - otherwise: returns `crab_angle_deg * gain_ref_speed / max(target_speed, v_min)`.
///     `v_min` floors the effective speed so creep / station-keep
///     (`target_speed → 0`) can't blow the gain up (or divide by zero). The
///     caller must pass a strictly-positive `v_min` (the parameter validator
///     enforces `> 0`); `target_speed` may be any value, including 0.
///
/// Pure (not a method) so it can be unit-tested across speeds with no ROS
/// scaffolding — the same reason `slewLimitError` / `lookaheadPoint` live here.
inline double gainScheduleScale(
  double crab_angle_deg, double gain_ref_speed, double v_min, double target_speed)
{
  if (!(gain_ref_speed > 0.0)) {
    return crab_angle_deg;
  }
  // A non-finite target_speed (NaN/Inf from a stale or wild estimate) would
  // propagate through std::max into the divisor and command NaN crab; treat it
  // as the floor so the result stays finite for finite crab_angle/gain_ref_speed/v_min.
  const double safe_target_speed = std::isfinite(target_speed) ? target_speed : v_min;
  const double v = std::max(safe_target_speed, v_min);
  return crab_angle_deg * gain_ref_speed / v;
}

/// ±(90° − ε) limit on the post-schedule crab angle, ε = 5° (#100).
///
/// The PID clamps its own output to ±90°, but `gainScheduleScale` multiplies
/// *after* that clamp: at a railed PID and schedule factor > 1 the scheduled
/// crab exceeds perpendicular (108° at Bizzy's 1.2 factor, 324° pre-wrap at
/// the low-speed 3.6 factor). Past 90° the along-track component of
/// `target_heading = base_heading + crab_angle` goes negative and the heading
/// loop converges to a stable wrong-course equilibrium — the 2026-07-21
/// Massabesic sail-away (bag `2026-07-21T17-26-41`,
/// unh_echoboats_project11#381). Clamping the *scheduled* angle to ±85° keeps
/// the along-track component strictly positive while preserving the full
/// cross-track authority of a near-perpendicular approach.
///
/// Deliberately a constant, NOT a ROS parameter: |crab| < 90° is a correctness
/// invariant of the control law, and a configurable limit could be set past
/// perpendicular under field pressure, re-introducing the sail-away. The PID's
/// internal ±90° clamp is intentionally left unchanged — integral windup is
/// bounded inside the PID (conditional integration + i_min/i_max), so trimming
/// the scheduled output here has no windup effect.
constexpr double kPostScheduleCrabClampDeg = 85.0;

/// Clamp the gain-scheduled crab angle to ±`kPostScheduleCrabClampDeg`.
///
/// A non-finite input (NaN/Inf from a wild upstream value) returns 0.0 — no
/// crab correction, follow the base course — rather than letting a non-finite
/// angle propagate into `target_heading` (the same fail-safe idiom as
/// `turnSpeedFactor`'s non-finite branch). In production the input is finite:
/// the PID clamps at ±90° and `gainScheduleScale` preserves finiteness.
///
/// Pure (not a method) so it can be unit-tested across schedule factors with no
/// ROS scaffolding — the same reason `gainScheduleScale` / `slewLimitError` /
/// `lookaheadPoint` live here.
inline double clampPostScheduleCrab(double crab_angle_deg)
{
  if (!std::isfinite(crab_angle_deg)) {
    return 0.0;
  }
  return std::clamp(crab_angle_deg, -kPostScheduleCrabClampDeg, kPostScheduleCrabClampDeg);
}

/// Regulate the commanded surge on a turn by the magnitude of the crab angle (#87).
///
/// CrabbingPathFollower commands `linear.x = target_speed / cos(crab_angle)`:
/// when the cross-track PID drives a large crab angle on a turn, that division
/// *inflates* the surge exactly when the boat is turning hardest (+18% commanded
/// surge, +60% modelled current draw in turns vs. straights; field data
/// 2026-06-30, quad coulomb model). This factor pre-multiplies `target_speed` to
/// counter that inflation, slowing the boat in proportion to how hard it is
/// crabbing.
///
/// Contract:
///   - `max_crab_deg <= 0`: disabled (the default) — returns 1.0 always, so
///     there is no behavior change until a platform opts in (mirrors the
///     `gain_ref_speed = 0` default-off idiom in `gainScheduleScale`).
///   - otherwise: returns `clamp(1 - |crab_angle_deg| / max_crab_deg, min_factor, 1.0)`.
///     Zero crab -> 1.0 (no slowdown on straights); `|crab| >= max_crab_deg` ->
///     `min_factor` (maximum regulation). `min_factor` floors the slowdown so the
///     boat never stalls mid-turn; the caller passes it in `[0, 1]` (the
///     parameter validator enforces that band).
///   - A non-finite crab angle (NaN/Inf from a wild PID output) is treated as the
///     max-crab magnitude -> `min_factor`, so a wild input slows the boat rather
///     than propagating a non-finite factor into the commanded surge.
///
/// Pure (not a method) so it can be unit-tested across crab angles with no ROS
/// scaffolding — the same reason `gainScheduleScale` / `slewLimitError` /
/// `lookaheadPoint` live here.
inline double turnSpeedFactor(
  double crab_angle_deg, double max_crab_deg, double min_factor)
{
  if (!(max_crab_deg > 0.0)) {
    return 1.0;
  }
  if (!std::isfinite(crab_angle_deg)) {
    return min_factor;
  }
  const double frac = std::abs(crab_angle_deg) / max_crab_deg;
  return std::clamp(1.0 - frac, min_factor, 1.0);
}

/// Radius of the circle circumscribing the triangle a-b-c — the local radius of
/// curvature of the path passing through those three points (#89).
///
/// Formula: R = |AB|·|BC|·|CA| / (4·Area), where Area is the (unsigned) area of
/// triangle abc and |AB| etc. are the side lengths. The twice-signed-area is the
/// 2D cross product of AB and BC, so 4·Area = 2·|AB × BC|.
///
/// Returns `+infinity` for every degenerate input — collinear points (zero
/// area → a straight line, curvature 0), coincident points (fewer than three
/// distinct points, so no circle is defined), or any non-finite coordinate. A
/// single `!isfinite` guard on the result covers all three: collinear/coincident
/// drive the divisor to 0 (→ inf or 0/0 → NaN), and a NaN coordinate propagates
/// to a NaN result; both map to infinity. Infinity is the "straight, no
/// curvature" sentinel that `curvatureSpeedFactor` turns into no slowdown — the
/// safe default for geometry we can't interpret.
///
/// Pure (not a method) so it can be unit-tested with no ROS scaffolding — the
/// same reason `turnSpeedFactor` / `lookaheadPoint` live here.
inline double circumscribedRadius(
  const geometry_msgs::msg::Point & a,
  const geometry_msgs::msg::Point & b,
  const geometry_msgs::msg::Point & c)
{
  const double abx = b.x - a.x;
  const double aby = b.y - a.y;
  const double bcx = c.x - b.x;
  const double bcy = c.y - b.y;
  const double cax = a.x - c.x;
  const double cay = a.y - c.y;
  const double ab = std::hypot(abx, aby);
  const double bc = std::hypot(bcx, bcy);
  const double ca = std::hypot(cax, cay);
  // Twice the signed triangle area (the 2D cross product of AB and BC); its
  // magnitude is 2·Area, so 4·Area == 2·|cross|.
  const double cross = abx * bcy - aby * bcx;
  const double radius = (ab * bc * ca) / (2.0 * std::abs(cross));
  if (!std::isfinite(radius)) {
    return std::numeric_limits<double>::infinity();
  }
  return radius;
}

/// Anticipatory turn-speed factor from the local path radius of curvature (#89).
///
/// The reactive `turnSpeedFactor` slows the boat in proportion to the crab angle
/// it is *already* holding — a beat late into a turn. This factor is the
/// anticipatory half: given the circumscribed radius of the path geometry ahead
/// (see `circumscribedRadius`), it slows the boat *before* the apex of a tight
/// bend. The caller composes the two via `min()`.
///
/// Contract:
///   - `min_radius <= 0`: disabled (the default) — returns 1.0 always, so there
///     is no behavior change until a platform opts in (mirrors the
///     `turn_speed_max_crab_deg = 0` default-off idiom in `turnSpeedFactor`).
///   - `radius` non-finite (a straight/degenerate fit) or `radius >= min_radius`
///     (a gentle bend): returns 1.0 (no slowdown).
///   - otherwise (a tight turn, `radius < min_radius`): returns
///     `clamp(radius / min_radius, min_factor, 1.0)` — the tighter the turn the
///     lower the factor, floored at `min_factor` so the boat never stalls
///     mid-turn. `min_factor` is the SAME floor `turnSpeedFactor` uses (the two
///     regulators share one "slowest I'll go in a turn" knob).
///
/// Pure (not a method) so it can be unit-tested across radii with no ROS
/// scaffolding — the same reason `circumscribedRadius` / `turnSpeedFactor` live
/// here.
inline double curvatureSpeedFactor(
  double radius, double min_radius, double min_factor)
{
  if (!(min_radius > 0.0)) {
    return 1.0;
  }
  if (!std::isfinite(radius) || radius >= min_radius) {
    return 1.0;
  }
  return std::clamp(radius / min_radius, min_factor, 1.0);
}

/// Result of `scanForward`: the segment the vehicle is on (or the done
/// sentinel) and the geometry of the vehicle relative to that segment's start,
/// in the terms `computeVelocityCommands` has always used.
struct CursorScan
{
  int segment = 0;                 ///< segment index, or poses.size()-1 when done
  bool done = false;               ///< true: the vehicle is past the end of the path
  double segment_azimuth = 0.0;    ///< atan2 of the segment (radians)
  double segment_distance = 0.0;   ///< segment length (m)
  double vehicle_distance = 0.0;   ///< vehicle distance from the segment start (m)
  double sin_error_azimuth = 0.0;  ///< sin(vehicle azimuth - segment azimuth)
  double cos_error_azimuth = 0.0;  ///< cos(vehicle azimuth - segment azimuth)
  double progress = 0.0;           ///< signed along-track distance from the start (m)
  /// true: the vehicle or a plan pose the scan reached is NaN/Inf, or their
  /// coordinates are so large the derived distances overflow; `segment` is
  /// the segment where the scan stopped, `done` is false, and the geometry
  /// fields are not meaningful. The caller must reject the input, not steer.
  bool non_finite_input = false;
  /// With `non_finite_input`, which side was bad. true: the PLAN side, or
  /// cannot tell: a segment end point is NaN/Inf, or a distance overflowed
  /// and the segment is not provably sane (an end point coordinate beyond
  /// `kSaneCoordinateLimit`) or the vehicle's own coordinates are not beyond
  /// that limit. false: the VESSEL side, only when it is certain: a NaN/Inf
  /// vehicle position with finite segment end points, or an overflow with
  /// every end point coordinate within the limit and a vehicle coordinate
  /// beyond it. Always false when `non_finite_input` is false.
  bool bad_segment = false;
};

/// Largest coordinate magnitude (m) `scanForward` treats as provably sane when
/// it decides which input made a distance overflow: a quarter of DBL_MAX. With
/// every segment end point coordinate within it, the segment's own differences
/// and length cannot overflow, and a difference to the vehicle can overflow
/// only when a vehicle coordinate exceeds about 0.45 DBL_MAX, so the overflow
/// is the vehicle's own magnitude. No real plan or position comes near it.
constexpr double kSaneCoordinateLimit = std::numeric_limits<double>::max() / 4.0;

/// True when |x| and |y| of `p` are both at most `kSaneCoordinateLimit`
/// (false for NaN).
inline bool isSaneMagnitude(const geometry_msgs::msg::Point & p)
{
  return std::fabs(p.x) <= kSaneCoordinateLimit && std::fabs(p.y) <= kSaneCoordinateLimit;
}

/// True when x and y of `p` are both finite (not NaN, not +/-Inf).
inline bool isFinitePoint(const geometry_msgs::msg::Point & p)
{
  return std::isfinite(p.x) && std::isfinite(p.y);
}

/// True when the x/y position and all four orientation components of `p` are
/// finite. For the VESSEL pose: the follower steers from the vessel's yaw, so
/// a NaN quaternion is as bad as a NaN position. A zero quaternion is finite
/// and passes. (z is not used by the follower and is not checked.)
inline bool isFinitePose(const geometry_msgs::msg::Pose & p)
{
  const auto & q = p.orientation;
  return isFinitePoint(p.position) && std::isfinite(q.x) && std::isfinite(q.y) &&
         std::isfinite(q.z) && std::isfinite(q.w);
}

/// Index of the first PLAN pose whose x/y position is not finite, or -1 when
/// every position is finite. setPlan rejects a plan with any such pose, so the
/// scan, the look-ahead and the curvature regulator never read one.
///
/// Only x and y are checked because they are all the follower reads of a
/// plan pose's geometry (scan, back-step, look-ahead, curvature fit, cursor
/// mapping, goal-move test, markers). It also reads each pose's header stamp
/// (segment speed) and the first pose's frame_id (markers), and never reads a
/// plan orientation or z. Orientation is deliberately NOT checked: rejecting
/// it would abort (INVALID_PATH) a line that steered fine before, and real
/// sources of NaN plan orientations exist (marine_nav_utilities
/// adjustPathOrientations on an exactly east or west leg, rolker/
/// unh_marine_navigation#119, copied into the plan by Smac).
inline int firstNonFinitePosition(const std::vector<geometry_msgs::msg::PoseStamped> & poses)
{
  for (std::size_t i = 0; i < poses.size(); ++i) {
    if (!isFinitePoint(poses[i].pose.position)) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

/// True when all six components of `t` are finite. The follower checks its
/// command with this before returning it, so no NaN/Inf reaches cmd_vel.
inline bool isFiniteTwist(const geometry_msgs::msg::Twist & t)
{
  return std::isfinite(t.linear.x) && std::isfinite(t.linear.y) &&
         std::isfinite(t.linear.z) && std::isfinite(t.angular.x) &&
         std::isfinite(t.angular.y) && std::isfinite(t.angular.z);
}

/// Advance the segment cursor forward along the path until the vehicle's
/// along-track projection lies before the end of a segment, and return that
/// segment's geometry; or report `done` when the vehicle is past the end of the
/// LAST segment. `start_segment` is first clamped into the traversable range
/// `[0, poses.size() - 2]`, and from there the cursor only moves forward. The
/// clamp can move a start back: a start at or past the done sentinel becomes
/// the last segment, so a vehicle before the end then reports that segment,
/// not done. The follower does the same clamp itself before the call: the
/// sentinel is not a latch, so it seeds the scan with
/// `std::min(current_segment_, segment_count - 1)` (stepped back at most one
/// segment by its re-localisation) and lets the scan decide again each cycle,
/// so a boat that drifted back alongside the line re-engages. The clamp here
/// keeps any other caller in range.
/// Fewer than two poses is `done`.
///
/// The done sentinel is `poses.size() - 1` (the index of the final pose, one
/// past the last traversable segment), the value the follower stores in its
/// cursor when this scan reports done. This function never reads a pose beyond the
/// final one: the in-line scan it replaces advanced the cursor to that sentinel
/// and then read `poses[sentinel + 1]`, one element past the vector, when a
/// boat overran the end of its last segment (at 20 m/s with a 10 m goal
/// tolerance that happens on every survey line); copying that out-of-bounds
/// PoseStamped threw `std::bad_alloc` from its garbage frame_id and the
/// controller server aborted the whole follow_path action (2026-10-21).
///
/// A NaN/Inf vehicle position or segment end point makes every comparison
/// false, which would read as "past the end" and report a silent `done`; the
/// scan instead stops and sets `non_finite_input` (never `done`). It does the
/// same when finite but huge coordinates overflow the segment or vehicle
/// distances to Inf. `bad_segment` then says whether the plan or the vehicle
/// was the bad input; an overflow is blamed on the vehicle only when the
/// segment's end points are within `kSaneCoordinateLimit` and the vehicle's
/// own coordinates are not, and on the plan (the follower's abort) otherwise,
/// including whenever it cannot tell.
inline CursorScan scanForward(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses,
  int start_segment, const geometry_msgs::msg::Point & vehicle)
{
  CursorScan scan;
  const int last = static_cast<int>(poses.size()) - 1;
  if (last < 1) {
    scan.segment = std::max(last, 0);
    scan.done = true;
    return scan;
  }
  int segment = std::clamp(start_segment, 0, last - 1);
  for (;;) {
    const auto & a = poses[segment].pose.position;
    const auto & b = poses[segment + 1].pose.position;
    scan.segment = segment;
    if (!isFinitePoint(vehicle) || !isFinitePoint(a) || !isFinitePoint(b)) {
      scan.non_finite_input = true;
      scan.bad_segment = !isFinitePoint(a) || !isFinitePoint(b);
      return scan;
    }
    const double sx = b.x - a.x;
    const double sy = b.y - a.y;
    scan.segment_azimuth = std::atan2(sy, sx);
    scan.segment_distance = std::hypot(sx, sy);
    // vehicle distance and azimuth relative to the segment's start point
    const double dx = a.x - vehicle.x;
    const double dy = a.y - vehicle.y;
    scan.vehicle_distance = std::hypot(dx, dy);
    const double error_azimuth = std::atan2(-dy, -dx) - scan.segment_azimuth;
    scan.sin_error_azimuth = std::sin(error_azimuth);
    scan.cos_error_azimuth = std::cos(error_azimuth);
    scan.progress = scan.vehicle_distance * scan.cos_error_azimuth;
    // Finite but huge coordinates (|x| near 1e308) overflow the differences
    // and distances to Inf, and `progress < segment_distance` would then read
    // as past the end: the same silent done as a NaN input. Which input made
    // it overflow is decided from each input's own magnitude, not from which
    // distance overflowed: a finite segment far out (a=(1.5e308, 1.5e308),
    // b=(1.4e308, 1.5e308)) overflows the distance to a vessel at (0, 0), and
    // that is the plan's fault. The vessel is blamed only when the segment is
    // provably sane and the vessel's coordinates are what is huge; anything
    // else, including a case it cannot tell, is plan-side (the abort).
    if (!std::isfinite(scan.segment_distance) || !std::isfinite(scan.vehicle_distance) ||
      !std::isfinite(scan.progress) || !std::isfinite(scan.sin_error_azimuth))
    {
      scan.non_finite_input = true;
      const bool vessel_side =
        isSaneMagnitude(a) && isSaneMagnitude(b) && !isSaneMagnitude(vehicle);
      scan.bad_segment = !vessel_side;
      return scan;
    }
    if (scan.progress < scan.segment_distance) {
      return scan;
    }
    if (segment + 1 >= last) {
      // Past the end of the last segment: done. The sentinel is the final
      // pose's index; nothing beyond it is ever read.
      scan.segment = last;
      scan.done = true;
      return scan;
    }
    ++segment;
  }
}

/// Distance still to go for the stall monitor (stall_monitor.hpp): the
/// distance from the vehicle to its foot on segment `segment` (the along-track
/// projection clamped onto the segment) plus the arc length from that foot to
/// the end of the path. On a segment that is the remaining arc length plus the
/// cross-track distance; behind a segment start it is the distance to that
/// start plus the arc; with `segment` on the done sentinel (or past it) it is
/// the straight distance to the final pose. Fewer than one pose gives 0. Never
/// reads past the final pose.
inline double distanceToGo(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses,
  int segment, const geometry_msgs::msg::Point & vehicle)
{
  if (poses.empty()) {
    return 0.0;
  }
  const int last = static_cast<int>(poses.size()) - 1;
  if (segment >= last) {
    const auto & g = poses[last].pose.position;
    return std::hypot(vehicle.x - g.x, vehicle.y - g.y);
  }
  segment = std::max(segment, 0);
  const auto & a = poses[segment].pose.position;
  const auto & b = poses[segment + 1].pose.position;
  const double sx = b.x - a.x;
  const double sy = b.y - a.y;
  const double seg_len = std::hypot(sx, sy);
  double foot_x = a.x;
  double foot_y = a.y;
  double along = 0.0;
  if (seg_len > 1e-9) {
    along = std::clamp(
      ((vehicle.x - a.x) * sx + (vehicle.y - a.y) * sy) / seg_len, 0.0, seg_len);
    foot_x = a.x + along * sx / seg_len;
    foot_y = a.y + along * sy / seg_len;
  }
  double to_go = std::hypot(vehicle.x - foot_x, vehicle.y - foot_y) + (seg_len - along);
  for (int i = segment + 1; i < last; ++i) {
    const auto & p = poses[i].pose.position;
    const auto & q = poses[i + 1].pose.position;
    to_go += std::hypot(q.x - p.x, q.y - p.y);
  }
  return to_go;
}

/// Steering for a vehicle past the end of the path (`scanForward` reported
/// `done`) whose goal is not reached yet: what the follower commands instead of
/// a zero command, the way nav2's pure-pursuit controllers clamp their carrot
/// to the final pose and keep steering until the goal checker succeeds.
struct PastEndSteering
{
  double distance = 0.0;        ///< straight distance from the vehicle to the final pose (m)
  double bearing = 0.0;         ///< heading to steer (radians, plan frame)
  double heading_error = 0.0;   ///< bearing - vehicle yaw, wrapped to [-pi, pi]
  double speed_fraction = 0.0;  ///< fraction of the path speed to command (0 = stop)
};

/// The speed fraction past the end of the path, as a function of the heading
/// error to the final pose:
///
///   - `speed_factor <= 0` (or not finite): 0, the zero command (the behaviour
///     before 2026-10-22, kept as an off switch);
///   - otherwise `max(floor, speed_factor * cos(heading_error))`, with
///     `floor = clamp(min_speed_factor, 0, speed_factor)`.
///
/// Pointing at the final pose the vehicle runs at `speed_factor` of the path
/// speed; with the final pose abeam or behind (|error| >= 90 deg, cos <= 0) it
/// slows to the floor, which shrinks its turning circle (radius = speed / yaw
/// rate) so it can turn back onto a point it overshot. A nonzero floor keeps
/// the command above the stall monitor's zero-command threshold while it turns.
inline double pastEndSpeedFraction(
  double heading_error, double speed_factor, double min_speed_factor)
{
  if (!(std::isfinite(speed_factor) && speed_factor > 0.0)) {
    return 0.0;
  }
  const double floor = std::isfinite(min_speed_factor) ?
    std::clamp(min_speed_factor, 0.0, speed_factor) : 0.0;
  const double c = std::isfinite(heading_error) ? std::cos(heading_error) : -1.0;
  return std::max(floor, speed_factor * c);
}

/// Steer from `vehicle` (yaw `vehicle_yaw`) to `end`, the final pose of the
/// path, whose last segment starts at `segment_start`. The bearing is the
/// line of sight from the vehicle to the final pose. A vehicle sitting on the
/// final pose (closer than 1 mm) has no line of sight; it steers the last
/// segment's azimuth instead (its own yaw if that segment is degenerate too).
inline PastEndSteering pastEndSteering(
  const geometry_msgs::msg::Point & vehicle, double vehicle_yaw,
  const geometry_msgs::msg::Point & segment_start, const geometry_msgs::msg::Point & end,
  double speed_factor, double min_speed_factor)
{
  PastEndSteering s;
  const double dx = end.x - vehicle.x;
  const double dy = end.y - vehicle.y;
  s.distance = std::hypot(dx, dy);
  if (s.distance > 1e-3) {
    s.bearing = std::atan2(dy, dx);
  } else {
    const double sx = end.x - segment_start.x;
    const double sy = end.y - segment_start.y;
    s.bearing = std::hypot(sx, sy) > 1e-9 ? std::atan2(sy, sx) : vehicle_yaw;
  }
  const double e = s.bearing - vehicle_yaw;
  s.heading_error = std::atan2(std::sin(e), std::cos(e));
  s.speed_fraction = pastEndSpeedFraction(s.heading_error, speed_factor, min_speed_factor);
  return s;
}

/// Signed along-track distance of point `p` projected onto the segment a->b,
/// measured from `a`. Negative means `p` is behind the segment start. A
/// degenerate (zero-length) segment returns 0.
inline double alongTrackProjection(
  const geometry_msgs::msg::Point & a,
  const geometry_msgs::msg::Point & b,
  const geometry_msgs::msg::Point & p)
{
  const double sx = b.x - a.x;
  const double sy = b.y - a.y;
  const double seg_len = std::hypot(sx, sy);
  if (seg_len < 1e-9) {
    return 0.0;
  }
  return ((p.x - a.x) * sx + (p.y - a.y) * sy) / seg_len;
}

/// Arc-length window for mapCursorToNewPath candidate selection: absolute
/// floor (m) and fraction of the new path's total length. The window must be
/// large enough to absorb representation differences (density flips, corridor
/// reshapes, modest front-truncation) yet smaller than a survey leg, so a
/// laterally reshaped leg can never be captured by an adjacent parallel leg
/// that is close in space but far away in arc length.
constexpr double kCursorWindowMinMeters = 25.0;
constexpr double kCursorWindowFraction = 0.1;

/// Map the follower's segment cursor from one representation of a path onto
/// another representation of the SAME goal — a different pose density (sparse
/// per-waypoint nominal vs dense station-resampled reshape), a lateral
/// corridor reshape, or a front-truncated re-issue (#99; the 2026-07-21
/// Massabesic sail-away, unh_echoboats_project11#381). A raw index is
/// meaningless across representations, so the cursor is re-anchored
/// geometrically:
///
///   - anchor = the old current segment's START point, at arc-length position
///     `s_old` along the old path;
///   - candidates = new-path segments whose arc-length interval lies within a
///     bounded window of `s_old` (`kCursorWindowMinMeters` /
///     `kCursorWindowFraction`); the nearest candidate to the anchor wins;
///   - the window result is kept unless it is grossly worse than the global
///     nearest (3x + 1 m) — then the global nearest wins, tie-broken among
///     near-equal candidates (2x + 1 m) toward the old arc position, and
///     `*used_global_fallback` (when provided) is set so the caller can log.
///
/// The bounded window is what preserves the 2026-06-04 anti-snap-back
/// property (#250: never re-localize far backward mid-weave) and what rejects
/// adjacent-parallel-leg capture on boustrophedon patterns. Identical
/// representations (same pose count and endpoints) short-circuit to the old
/// index. Degenerate inputs (fewer than two poses on either path) return 0. A
/// done-sentinel or out-of-range old index is clamped to the old path's last
/// traversable segment before anchoring. The return value is always a
/// traversable segment index in [0, new_poses.size() - 2] — never the
/// done-sentinel — so a re-issue near the goal finishes via the compute-side
/// forward scan and the goal checker instead of stalling on a zero command.
inline int mapCursorToNewPath(
  const std::vector<geometry_msgs::msg::PoseStamped> & old_poses,
  int old_segment,
  const std::vector<geometry_msgs::msg::PoseStamped> & new_poses,
  bool * used_global_fallback = nullptr)
{
  if (used_global_fallback) {
    *used_global_fallback = false;
  }
  const int new_last = static_cast<int>(new_poses.size()) - 1;
  if (new_last < 1 || old_poses.size() < 2) {
    return 0;
  }
  const int old_last = static_cast<int>(old_poses.size()) - 1;
  const int old_seg = std::clamp(old_segment, 0, old_last - 1);

  // Fast path: same representation — same pose count and same endpoints —
  // keep the cursor (clamped into the new traversable range).
  {
    const auto & of = old_poses.front().pose.position;
    const auto & nf = new_poses.front().pose.position;
    const auto & ob = old_poses.back().pose.position;
    const auto & nb = new_poses.back().pose.position;
    if (old_poses.size() == new_poses.size() &&
      std::hypot(nf.x - of.x, nf.y - of.y) < 1e-6 &&
      std::hypot(nb.x - ob.x, nb.y - ob.y) < 1e-6)
    {
      return std::clamp(old_segment, 0, new_last - 1);
    }
  }

  const auto & anchor = old_poses[old_seg].pose.position;
  double s_old = 0.0;
  for (int i = 0; i < old_seg; ++i) {
    const auto & a = old_poses[i].pose.position;
    const auto & b = old_poses[i + 1].pose.position;
    s_old += std::hypot(b.x - a.x, b.y - a.y);
  }

  std::vector<double> cum(new_poses.size(), 0.0);
  for (int i = 0; i < new_last; ++i) {
    const auto & a = new_poses[i].pose.position;
    const auto & b = new_poses[i + 1].pose.position;
    cum[i + 1] = cum[i] + std::hypot(b.x - a.x, b.y - a.y);
  }
  const double total_new = cum[new_last];
  const double window =
    std::max(kCursorWindowMinMeters, kCursorWindowFraction * total_new);

  // Point-to-segment distance from the anchor to new segment i.
  std::vector<double> dist(new_last, 0.0);
  for (int i = 0; i < new_last; ++i) {
    const auto & a = new_poses[i].pose.position;
    const auto & b = new_poses[i + 1].pose.position;
    const double sx = b.x - a.x;
    const double sy = b.y - a.y;
    const double len2 = sx * sx + sy * sy;
    double t = 0.0;
    if (len2 > 1e-18) {
      t = std::clamp(
        ((anchor.x - a.x) * sx + (anchor.y - a.y) * sy) / len2, 0.0, 1.0);
    }
    dist[i] = std::hypot(anchor.x - (a.x + t * sx), anchor.y - (a.y + t * sy));
  }

  int best_window = -1;
  double best_window_d = std::numeric_limits<double>::infinity();
  int best_global = 0;
  double best_global_d = std::numeric_limits<double>::infinity();
  for (int i = 0; i < new_last; ++i) {
    if (dist[i] < best_global_d) {
      best_global_d = dist[i];
      best_global = i;
    }
    const bool in_window =
      cum[i + 1] >= s_old - window && cum[i] <= s_old + window;
    if (in_window && dist[i] < best_window_d) {
      best_window_d = dist[i];
      best_window = i;
    }
  }

  if (best_window >= 0 && best_window_d <= 3.0 * best_global_d + 1.0) {
    return best_window;
  }

  // Window empty (e.g. heavy truncation pushed s_old past the new path) or
  // grossly worse than the global optimum: fall back to the global nearest,
  // tie-broken among near-equal candidates toward the old arc position.
  if (used_global_fallback) {
    *used_global_fallback = true;
  }
  int pick = best_global;
  double best_gap = std::numeric_limits<double>::infinity();
  for (int i = 0; i < new_last; ++i) {
    if (dist[i] <= 2.0 * best_global_d + 1.0) {
      const double gap = std::abs(0.5 * (cum[i] + cum[i + 1]) - s_old);
      if (gap < best_gap) {
        best_gap = gap;
        pick = i;
      }
    }
  }
  return pick;
}

}  // namespace marine_nav_crabbing_path_follower

#endif  // MARINE_NAV_CRABBING_PATH_FOLLOWER__PATH_GEOMETRY_HPP_
