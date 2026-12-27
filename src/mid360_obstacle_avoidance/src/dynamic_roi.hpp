#ifndef MID360_OBSTACLE_AVOIDANCE_DYNAMIC_ROI_HPP_
#define MID360_OBSTACLE_AVOIDANCE_DYNAMIC_ROI_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <set>
#include <stdexcept>
#include <string>
#include "roi_bounds.hpp"

namespace mid360_obstacle_avoidance
{
inline double dynamic_x(double distance, double lower = 1.555,
  double extension = 0.65, double interpolation = 1.38)
{
  if (!std::isfinite(distance) || !std::isfinite(lower) || !std::isfinite(extension) ||
    !std::isfinite(interpolation) || lower < 0 || extension < 0 || interpolation <= 0 ||
    !std::isfinite(lower + extension)) {throw std::invalid_argument("Invalid dynamic ROI input");}
  return lower + extension * std::clamp(distance / interpolation, 0.0, 1.0);
}

// For box two, 1 m of signed approach/overshoot corresponds to 1 m of X boundary.
// The far boundary is capped; invalid bounds are handled as a fail-safe fault.
inline double second_box_dynamic_x(double distance, double upper = 2.205)
{
  if (!std::isfinite(distance) || !std::isfinite(upper) || upper < 1.52 ||
    !std::isfinite(1.52 + distance))
  {throw std::invalid_argument("Invalid second-box dynamic ROI input");}
  return std::min(upper, 1.52 + distance);
}

struct LoadingContext
{
  std::string session, phase, map, reference, reason;
  uint64_t sequence = 0, version = 0;
  uint32_t box = 0;
  bool valid = false;
  bool direct_pose = false;
  std::array<double, 3> p18{}, p20{};
};
struct VehiclePose
{
  std::string source, map, reference, reason;
  uint64_t sequence = 0;
  double x = 0, y = 0, yaw = 0, acquisition = 0;
  bool valid = false;
  bool binding_invalidated = false;
};
struct DynamicConfig
{
  double lower = 1.555, extension = 0.65, interpolation = 1.38, max_age = 0.5;
  double translation_slack = 0.10, max_speed = 2.0;
  double yaw_slack = 10.0 * 3.14159265358979323846 / 180.0, max_yaw_rate = 1.0;
  bool geometry_verified = false, pose_semantics_verified = false;
  void validate() const
  {
    (void)dynamic_x(0, lower, extension, interpolation);
    (void)second_box_dynamic_x(0, lower + extension);
    for (double v : {max_age, translation_slack, max_speed, yaw_slack, max_yaw_rate}) {
      if (!std::isfinite(v) || v <= 0) {throw std::invalid_argument("Invalid dynamic ROI limits");}
    }
  }
};
struct DynamicResult
{
  std::string mode = "off", reason;
  bool fault = false, valid = true;
  double distance = std::numeric_limits<double>::quiet_NaN(), effective = 0;
  double calculated = std::numeric_limits<double>::quiet_NaN();
};

// All methods are called in the detector's mutually exclusive callback group.
// Configured bounds never enter this state machine as mutable storage.
class DynamicRoi
{
public:
  DynamicConfig config;
  bool enabled = false;
  LoadingContext context;
  double context_at = -1, pose_at = -1;
  uint64_t sequence = 0;
  void set_external_fault(bool fault) {external_fault_ = fault;}
  bool direct_pose() const {return context.direct_pose && context.box == 2;}
  bool minimum_mode() const {
    return context.box == 2 && (context.phase == "loading_min" || context.phase == "hold_min");
  }
  void record_applied(const DynamicResult & applied, double max_x) {
    if (enabled && minimum_mode() && context.phase == "loading_min" &&
        applied.mode == "dynamic" && applied.valid && !applied.fault) {
      minimum_applied_ = std::min(minimum_applied_, max_x);
    }
  }
  bool holding_pose(double now) const {
    return direct_pose() && direct_has_pose_ &&
      (direct_read_failed_ || now-pose_at > config.max_age);
  }

  bool set_enabled(bool value, const RoiBounds & manual, std::string & error, double now, bool continuous = false)
  {
    if (value) {
      if (!config.geometry_verified || !config.pose_semantics_verified) {
        error = "Geometry and controller pose freshness semantics must be verified before enabling";
        return false;
      }
      if (std::min(config.lower, 1.52) - manual.min_x < kMinRoiExtent) {
        error = "ROI 1 min_x is incompatible with the dynamic lower bound"; return false;
      }
      for (double boundary : {config.lower, 1.52, config.lower + config.extension}) {
        auto candidate = manual; candidate.max_x = boundary;
        if (!validate_roi_bounds(candidate, error)) {return false;}
      }
    }
    if (value) {
      error = input_error(now, true);
      if (!error.empty()) {return false;}
      const double dx=context.p20[0]-context.p18[0], dy=context.p20[1]-context.p18[1];
      const double length=std::hypot(dx, dy);
      if (context.phase == "loading" || context.phase == "unloading" || minimum_mode()) {
        if (!std::isfinite(length) || length < 1e-6) {
          error="POINT_18 and POINT_20 cannot coincide"; return false;
        }
        try {
          const double distance=((context.p20[0]-pose_.x)*dx+(context.p20[1]-pose_.y)*dy)/length;
          auto candidate=manual;
          candidate.max_x=context.box == 2 ? second_box_dynamic_x(distance, config.lower+config.extension) :
            dynamic_x(distance, config.lower, config.extension, config.interpolation);
          if (!validate_roi_bounds(candidate, error)) {return false;}
        } catch (const std::exception & e) {error=e.what(); return false;}
      }
    }
    if (enabled != value) {
      if (value && continuous && !direct_pose() && good_samples_ < 3) {
        error = "Continuous ROI switch requires three verified pose samples";
        return false;
      }
      enabled = value;
      minimum_applied_ = std::numeric_limits<double>::infinity();
      recovering_ = value && !direct_pose() && !continuous;
      good_samples_ = 0;
      ++sequence;
    }
    error = value ? "Dynamic ROI enabled; awaiting verified inputs and a fresh cloud" :
      "Dynamic ROI disabled; manual max_x restored";
    return true;
  }

  void receive_context(const LoadingContext & next, double now)
  {
    if (next.session.empty() || retired_sessions_.count(next.session)) {return;}
    if (next.session == context.session && next.sequence <= context.sequence) {return;}
    const bool new_session = next.session != context.session;
    const bool new_binding = new_session || next.version > context.version;
    if (next.session == context.session && next.version < context.version) {return;}
    if (new_binding) {
      minimum_applied_ = std::numeric_limits<double>::infinity();
      if (!context.session.empty() && next.session != context.session) {retired_sessions_.insert(context.session);}
      if (new_session) {hard_binding_error_.clear();}
      binding_error_.clear(); good_samples_ = 0; last_pose_at_ = -1;
      recovering_ = enabled;
      direct_has_pose_ = false; direct_read_failed_ = false;
    } else if (next.box != context.box || next.map != context.map || next.reference != context.reference ||
      next.p18 != context.p18 || next.p20 != context.p20 || next.direct_pose != context.direct_pose)
    {
      binding_error_ = "Target/context changed without a new target version";
    }
    if (!new_session && (next.map != context.map || next.reference != context.reference)) {
      hard_binding_error_ = "Map/reference changed within a scan session; a new verified scan session is required";
    }
    context = next; context_at = now; ++sequence;
    if (direct_pose()) {recovering_ = false;}
  }

  void receive_pose(const VehiclePose & next, double now)
  {
    if (direct_pose()) {
      if (next.source.empty()) {return;}
      if (next.source == pose_.source && next.sequence <= pose_.sequence && direct_has_pose_) {return;}
      if (next.binding_invalidated) {
        hard_binding_error_ = "Localization/map binding invalidated; a new scan session is required";
      }
      const bool finite = std::isfinite(next.x) && std::isfinite(next.y) &&
        std::isfinite(next.yaw) && std::isfinite(next.acquisition) && next.acquisition >= 0;
      if (!next.valid || !finite || next.binding_invalidated) {
        direct_read_failed_ = true; ++sequence; return;
      }
      if (next.map != context.map || next.reference != context.reference) {
        hard_binding_error_ = "Map/reference mismatch; a new scan session is required";
        ++sequence; return;
      }
      pose_ = next; pose_at = now; direct_has_pose_ = true; direct_read_failed_ = false;
      pose_error_.clear(); recovering_ = false; ++sequence; return;
    }
    if (next.source.empty() || retired_sources_.count(next.source)) {return;}
    if (next.source == pose_.source && next.sequence <= pose_.sequence) {return;}
    if (next.source != pose_.source) {
      if (!pose_.source.empty()) {retired_sources_.insert(pose_.source);}
      last_pose_at_ = -1; good_samples_ = 0; recovering_ = enabled;
    }
    pose_ = next; pose_at = now;
    pose_error_.clear();
    if (next.binding_invalidated && !context.map.empty()) {
      hard_binding_error_ = "Localization/map binding invalidated; a new verified scan session is required";
    }
    if (!next.valid || !std::isfinite(next.x) || !std::isfinite(next.y) ||
      !std::isfinite(next.yaw) || !std::isfinite(next.acquisition) || next.acquisition < 0 ||
      next.acquisition > config.max_age)
    {pose_error_ = next.reason.empty() ? "Invalid or late vehicle pose" : next.reason;}
    if (pose_error_.empty() && last_pose_at_ >= 0) {
      const double dt = now - last_pose_at_;
      if (dt <= 0 || std::hypot(next.x-last_pose_.x, next.y-last_pose_.y) >
        config.translation_slack + config.max_speed * dt ||
        std::abs(std::remainder(next.yaw-last_pose_.yaw, 2*3.14159265358979323846)) >
        config.yaw_slack + config.max_yaw_rate * dt)
      {pose_error_ = "Vehicle pose jumped beyond configured limits";}
    }
    // A jump starts a new recovery baseline, but never applies its shortened ROI.
    last_pose_ = next; last_pose_at_ = next.valid ? now : -1;
    const bool active = minimum_mode() || ((context.box == 2 || context.box == 4 || context.box == 6) &&
      (context.phase == "loading" || context.phase == "unloading"));
    if (pose_error_.empty() && input_error(now, active).empty()) {++good_samples_;}
    else {good_samples_ = 0; recovering_ = enabled;}
    ++sequence;
  }

  DynamicResult evaluate(const RoiBounds & manual, double now)
  {
    DynamicResult result;
    result.effective = manual.max_x;
    const bool track_minimum = minimum_mode();
    if (enabled && track_minimum && context.phase == "hold_min") {
      RoiBounds held = manual;
      held.max_x = minimum_applied_;
      if (std::isfinite(held.max_x) && validate_roi_bounds(held, result.reason)) {
        result.mode = "held";
        result.effective = held.max_x;
      } else {
        result.mode = "conservative";
        result.effective = std::max(manual.max_x, config.lower + config.extension);
        result.reason = "Waiting for a verified minimum ROI";
      }
      return result;
    }
    const bool active = track_minimum || ((context.box == 2 || context.box == 4 || context.box == 6) &&
      (context.phase == "loading" || context.phase == "unloading"));
    std::string error = input_error(now, active);
    if (enabled && track_minimum && error.empty() && holding_pose(now)) {
      error = "Waiting for a fresh vehicle pose";
    }
    if (!active && error.empty()) {
      result.mode = enabled ? "fixed" : "off";
      recovering_ = false; return result;
    }
    if (active && error.empty()) {
      const double dx = context.p20[0] - context.p18[0], dy = context.p20[1] - context.p18[1];
      const double length = std::hypot(dx, dy);
      if (!std::isfinite(length) || length < 1e-6) {error = "POINT_18 and POINT_20 cannot coincide";}
      else {
        result.distance = ((context.p20[0]-pose_.x)*dx + (context.p20[1]-pose_.y)*dy) / length;
        try {
          result.calculated = context.box == 2 ?
            second_box_dynamic_x(result.distance, config.lower + config.extension) :
            dynamic_x(result.distance, config.lower, config.extension, config.interpolation);
          result.effective = result.calculated;
        }
        catch (const std::exception & e) {error = e.what();}
      }
    }
    if (!enabled) {
      result.mode = error.empty() && active ? "preview" : "off";
      result.reason = error; result.effective = manual.max_x; return result;
    }
    if (!error.empty()) {
      recovering_ = true; good_samples_ = 0;
      result.mode = "fault"; result.reason = error; result.fault = true; result.valid = false;
      result.effective = std::max(manual.max_x, config.lower + config.extension);
    } else if (recovering_) {
      result.mode = "recovering"; result.reason = "Waiting for three valid pose samples and a fresh cloud";
      result.fault = true; result.valid = false;
      if (good_samples_ < 3) {result.effective = std::max(manual.max_x, config.lower + config.extension);}
    } else {
      result.mode = "dynamic";
      if (holding_pose(now)) {result.reason = "保持上次框，等待坐标";}
    }
    RoiBounds candidate = manual; candidate.max_x = result.effective;
    std::string validation;
    if (!validate_roi_bounds(candidate, validation)) {
      result.mode = "fault"; result.reason = validation; result.fault = true; result.valid = false;
      result.effective = std::max(manual.max_x, config.lower + config.extension);
    }
    if (track_minimum && result.fault) {
      candidate.max_x = std::max(manual.max_x, config.lower + config.extension);
      if (!validate_roi_bounds(candidate, validation)) {
        candidate = manual;
      }
      result.mode = "conservative";
      result.effective = candidate.max_x;
      result.distance = result.calculated = std::numeric_limits<double>::quiet_NaN();
      result.fault = false;
      result.valid = true;
    }
    return result;
  }

  void confirm_cloud(const RoiBounds & manual, double now, bool immediate=false)
  {
    const auto result = evaluate(manual, now);
    if (enabled && result.mode == "recovering" && (good_samples_ >= 3 || immediate)) {recovering_ = false; ++sequence;}
  }

private:
  std::string input_error(double now, bool require_pose = true)
  {
    if (external_fault_) {return "Multiple dynamic input publishers";}
    if (context_at < 0 || now-context_at > config.max_age) {return "Loading task heartbeat missing or stale";}
    if (!hard_binding_error_.empty()) {return hard_binding_error_;}
    if (!binding_error_.empty()) {return binding_error_;}
    if (!context.valid || context.phase == "fault") {return context.reason.empty() ? "Loading workflow fault" : context.reason;}
    if (!minimum_mode() && context.phase != "idle" && context.phase != "pickup" && context.phase != "loading" &&
      context.phase != "unloading" && context.phase != "return" && context.phase != "complete")
    {return "Unknown loading phase";}
    if (context.phase != "idle" && context.phase != "complete" && (context.box < 1 || context.box > 6))
    {return "Invalid box index";}
    if (!require_pose) {return {};}
    if (direct_pose()) {
      if (!direct_has_pose_) {return "Waiting for the first coordinate of this target";}
    } else if (pose_at < 0 || now-pose_at + pose_.acquisition > config.max_age) {return "Vehicle pose missing or stale";}
    if (!pose_error_.empty()) {return pose_error_;}
    if (context.map.empty() || pose_.map != context.map) {
      hard_binding_error_ = "Map identity mismatch; a new verified scan session is required"; return hard_binding_error_;
    }
    if (context.reference != "controller_table_0x100" || pose_.reference != context.reference) {
      hard_binding_error_ = "Pose reference mismatch; a new verified scan session is required"; return hard_binding_error_;
    }
    for (double v : context.p18) {if (!std::isfinite(v)) {return "Invalid POINT_18";}}
    for (double v : context.p20) {if (!std::isfinite(v)) {return "Invalid POINT_20";}}
    return {};
  }
  VehiclePose pose_, last_pose_;
  double last_pose_at_ = -1;
  double minimum_applied_ = std::numeric_limits<double>::infinity();
  unsigned good_samples_ = 0;
  bool recovering_ = false;
  bool external_fault_ = false;
  bool direct_has_pose_ = false, direct_read_failed_ = false;
  std::string binding_error_, hard_binding_error_, pose_error_;
  std::set<std::string> retired_sessions_, retired_sources_;
};
}  // namespace mid360_obstacle_avoidance
#endif
