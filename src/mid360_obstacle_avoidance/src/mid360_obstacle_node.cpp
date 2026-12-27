#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <filesystem>
#include <limits>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "cluster_detection.hpp"
#include "detector_config.hpp"
#include "multi_roi.hpp"
#include "dynamic_roi.hpp"
#include "second_box_motion.hpp"
#include "mid360_obstacle_avoidance/msg/second_box_motion.hpp"
#include "mid360_obstacle_avoidance/msg/second_box_detection_state.hpp"
#include "mid360_obstacle_avoidance/msg/loading_roi_context.hpp"
#include "mid360_obstacle_avoidance/msg/vehicle_pose_input.hpp"
#include "mid360_obstacle_avoidance/msg/dynamic_roi_state.hpp"
#include "mid360_obstacle_avoidance/srv/set_dynamic_roi_mode.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "interactive_markers/interactive_marker_server.hpp"
#include "interactive_markers/menu_handler.hpp"
#include "livox_ros_driver2/msg/custom_msg.hpp"
#include "mid360_obstacle_avoidance/msg/obstacle_status.hpp"
#include "mid360_obstacle_avoidance/msg/roi_state.hpp"
#include "mid360_obstacle_avoidance/msg/roi_collection.hpp"
#include "mid360_obstacle_avoidance/msg/detector_config.hpp"
#include "mid360_obstacle_avoidance/srv/apply_detector_config.hpp"
#include "mid360_obstacle_avoidance/srv/set_roi_boundary.hpp"
#include "mid360_obstacle_avoidance/srv/manage_rois.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "roi_yaml.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/header.hpp"
#include "std_msgs/msg/string.hpp"
#include "visualization_msgs/msg/interactive_marker.hpp"
#include "visualization_msgs/msg/interactive_marker_control.hpp"
#include "visualization_msgs/msg/interactive_marker_feedback.hpp"
#include "visualization_msgs/msg/marker.hpp"

class Mid360ObstacleNode : public rclcpp::Node
{
public:
  Mid360ObstacleNode() : Node("mid360_obstacle_avoidance")
  {
    input_topic_ = parameter<std::string>("input_topic", "/livox/lidar");
    expected_frame_ = parameter<std::string>("expected_frame", "livox_frame");
    min_x_ = parameter("roi_min_x", 0.2);
    max_x_ = parameter("roi_max_x", 1.7);
    min_y_ = parameter("roi_min_y", -0.4);
    max_y_ = parameter("roi_max_y", 0.8);
    min_z_ = parameter("roi_min_z", -0.1);
    max_z_ = parameter("roi_max_z", 0.5);
    startup_roi_ = current_roi();
    extra_rois_ = mid360_obstacle_avoidance::decode_extra_rois(
      parameter<std::string>("extra_roi_boxes", ""));
    startup_extra_rois_ = extra_rois_;
    extra_key_needed_ = !extra_rois_.empty();
    cluster_config_.distance = parameter("cluster_distance_threshold", 0.05);
    min_points_ = parameter<int64_t>("min_obstacle_points", 10);
    cluster_config_.min_diagonal = parameter("min_cluster_diagonal", 0.1);
    cluster_config_.min_volume = parameter("min_cluster_volume", 0.0);
    timing_enabled_ = parameter("timing_enabled", false);
    if (timing_enabled_) {timing_pub_ = create_publisher<std_msgs::msg::String>("~/timing", rclcpp::QoS(1).best_effort());}
    timeout_ = parameter("cloud_timeout", 0.5);
    detection_enabled_ = parameter("detection_enabled_on_start", false);
    enable_roi_editor_ = parameter("enable_roi_editor", false);
    enable_web_editor_ = parameter("enable_web_editor", false);
    roi_config_file_ = parameter<std::string>("roi_config_file", "");
    dynamic_.config.lower = parameter("dynamic_roi_lower_bound", 1.555);
    dynamic_.config.extension = parameter("dynamic_roi_extension", 0.65);
    dynamic_.config.interpolation = parameter("dynamic_roi_interpolation_distance", 1.38);
    dynamic_.config.max_age = parameter("dynamic_roi_max_input_age", 0.5);
    dynamic_.config.translation_slack = parameter("dynamic_roi_translation_slack", 0.10);
    dynamic_.config.max_speed = parameter("dynamic_roi_max_speed", 2.0);
    dynamic_.config.yaw_slack = parameter("dynamic_roi_yaw_slack", 0.17453292519943295);
    dynamic_.config.max_yaw_rate = parameter("dynamic_roi_max_yaw_rate", 1.0);
    dynamic_.config.geometry_verified = parameter("dynamic_roi_geometry_verified", false);
    dynamic_.config.pose_semantics_verified = parameter("dynamic_roi_pose_semantics_verified", false);
    dynamic_.config.validate();
    dynamic_yaml_needed_=dynamic_.config.geometry_verified || dynamic_.config.pose_semantics_verified ||
      dynamic_.config.lower!=1.555 || dynamic_.config.extension!=0.65 || dynamic_.config.interpolation!=1.38;
    validate_parameters();
    cluster_config_.min_points = static_cast<std::size_t>(min_points_);
    enabled_since_ = last_cloud_ = Clock::now();

    const auto qos = rclcpp::QoS(1).reliable().transient_local();
    status_pub_ = create_publisher<Status>("~/status", qos);
    roi_diagnostics_pub_ = create_publisher<std_msgs::msg::String>("~/roi_diagnostics", qos);
    stop_pub_ = create_publisher<std_msgs::msg::Bool>("~/stop_required", qos);
    detection_enabled_pub_ = create_publisher<std_msgs::msg::Bool>("~/detection_enabled", qos);
    detection_control_sub_ = create_subscription<std_msgs::msg::Bool>(
      "~/enable_detection", rclcpp::QoS(1).reliable().durability_volatile(),
      [this](std_msgs::msg::Bool::ConstSharedPtr command) {
        set_detection_enabled(command->data);
      });
    dynamic_pub_ = create_publisher<DynamicState>("~/dynamic_roi_state", qos);
    detection_snapshot_pub_ = create_publisher<DetectionState>("~/second_box_detection_state", qos);
    context_sub_ = create_subscription<LoadingMessage>("~/loading_context",
      rclcpp::QoS(1).reliable().durability_volatile(), [this](LoadingMessage::ConstSharedPtr m) {
        mid360_obstacle_avoidance::LoadingContext c;
        c.session=m->session_id; c.sequence=m->sequence; c.version=m->target_version;
        c.box=m->box_index; c.phase=m->phase; c.map=m->map_id; c.reference=m->header.frame_id=="controller_map" ? m->reference_point : "unexpected_frame";
        c.valid=m->valid && m->header.frame_id=="controller_map";
        c.direct_pose=m->direct_pose;
        c.reason=m->header.frame_id=="controller_map" ? m->reason : "Unexpected task coordinate frame"; c.p18=m->point18; c.p20=m->point20;
        const auto previous_session=dynamic_.context.session;
        const auto previous_version=dynamic_.context.version;
        dynamic_.receive_context(c, monotonic());
        motion_.bind(dynamic_.context.session, dynamic_.context.version, dynamic_.context.map);
        // The existing revision also guards mode changes against a replaced task.
        if (previous_session!=dynamic_.context.session || previous_version!=dynamic_.context.version) {
          ++roi_revision_;
          detection_snapshot_=DetectionState{};
        }
        publish();
      });
    pose_sub_ = create_subscription<PoseMessage>("~/vehicle_pose",
      rclcpp::QoS(1).reliable().durability_volatile(), [this](PoseMessage::ConstSharedPtr m) {
        const double callback_started = timing_enabled_ ? monotonic() : 0;
        mid360_obstacle_avoidance::VehiclePose p;
        p.source=m->source_id; p.sequence=m->sequence; p.map=m->map_id;
        p.reference=m->reference_point; p.x=m->x; p.y=m->y; p.yaw=m->yaw;
        p.valid=m->valid && m->header.frame_id=="controller_map" &&
          (m->localization_state==2 || m->localization_state==6);
        p.binding_invalidated=m->binding_invalidated || m->header.frame_id!="controller_map" ||
          ((!dynamic_.direct_pose() || m->valid) && m->localization_state!=2 && m->localization_state!=6);
        p.reason=m->header.frame_id=="controller_map" ? m->reason : "Unexpected vehicle coordinate frame"; p.acquisition=m->acquisition_seconds;
        dynamic_.receive_pose(p, monotonic()); publish();
        if (timing_enabled_) {
          std::ostringstream out; out.precision(17);
          out << "{\"stage\":\"pose_applied\",\"sequence\":" << m->sequence
              << ",\"started\":" << callback_started << ",\"at\":" << monotonic()
              << ",\"max_x\":" << dynamic_result_.effective << "}";
          std_msgs::msg::String event; event.data=out.str(); timing_pub_->publish(event);
        }
      });
    motion_sub_ = create_subscription<mid360_obstacle_avoidance::msg::SecondBoxMotion>(
      "~/second_box_motion", rclcpp::QoS(1).reliable().durability_volatile(),
      [this](mid360_obstacle_avoidance::msg::SecondBoxMotion::ConstSharedPtr m) {
        if (dynamic_.direct_pose()) {return;}
        mid360_obstacle_avoidance::MotionSample s;
        s.source=m->source_id; s.sequence=m->sequence; s.session=m->session_id;
        s.version=m->target_version; s.map=m->map_id; s.mode=m->mode; s.strategy=m->motion_start;
        s.valid=m->valid && m->header.frame_id=="controller_map"; s.qualified=m->qualified;
        s.reason=m->reason; s.qualification=m->qualification_id; s.stage=m->stage;
        s.stamp=m->header.stamp.sec+m->header.stamp.nanosec*1e-9;
        s.distance=m->estimated_remaining; s.speed=m->feedback_speed;
        s.uncertainty=m->uncertainty_m; s.clock_uncertainty=m->clock_uncertainty_s;
        s.source_age=m->source_age_s;
        motion_.receive(s,monotonic(),now().seconds());
        const auto fault=motion_.health(monotonic());
        if (fault!=last_motion_fault_) {last_motion_fault_=fault;publish();}
      });
    dynamic_service_ = create_service<DynamicMode>("~/set_dynamic_roi_mode",
      [this](const std::shared_ptr<DynamicMode::Request> req,
        std::shared_ptr<DynamicMode::Response> res) {
        if (req->expected_revision != roi_revision_) {res->message="Configuration changed; refresh and retry";}
        else {
          const bool changed = req->enabled != dynamic_.enabled;
          bool valid=true;
          if (req->enabled) {
            try {
              auto check=locked_settings();
              for (double boundary : {dynamic_.config.lower, 1.52, dynamic_.config.lower+dynamic_.config.extension}) {
                check.roi.max_x=boundary; check.validate();
              }
            } catch (const std::exception & e) {valid=false; res->message=e.what();}
          }
          const auto task_publishers=count_publishers(std::string(get_fully_qualified_name())+"/loading_context");
          const auto pose_publishers=count_publishers(std::string(get_fully_qualified_name())+"/vehicle_pose");
          dynamic_.set_external_fault(task_publishers > 1 || pose_publishers > 1);
          if (req->enabled && valid && (task_publishers != 1 || pose_publishers != 1)) {
            valid=false; res->message=task_publishers > 1 || pose_publishers > 1 ?
              "Multiple dynamic input publishers" : task_publishers == 0 ?
              "Loading task heartbeat publisher missing" : "Vehicle pose publisher missing";
          }
          const bool continuous=detection_enabled_ && status_.data_valid && !cloud_timed_out() &&
            !dynamic_result_.fault && (!dynamic_pending_cloud_ || roi_handoff_pending_);
          res->success=valid && dynamic_.set_enabled(req->enabled, locked_roi(), res->message,
                                                     monotonic(), continuous);
          if (res->success && req->enabled) {dynamic_yaml_needed_=true;}
          if (res->success && changed) {
            ++roi_revision_;
            // Keep a trustworthy prior cloud's decision until the first cloud under the new ROI.
            // Do not suppress an existing pending-cloud stop or a dynamic fault.
            roi_handoff_pending_=continuous;
            dynamic_pending_cloud_=detection_enabled_;
          }
        }
        publish(); if (editor_enabled()) {refresh_editor_markers();}
        res->state=dynamic_message();
      });
    cargo_y_service_ = create_service<std_srvs::srv::SetBool>("~/set_cargo_y_limit",
      [this](const std_srvs::srv::SetBool::Request::SharedPtr request,
        std_srvs::srv::SetBool::Response::SharedPtr response) {
        auto roi = locked_roi();
        if (request->data) {roi.max_y = 0.05;}
        if (!validate_roi_bounds(roi, response->message)) {return;}
        if (cargo_y_limited_ != request->data) {
          const bool continuous = status_.data_valid && !cloud_timed_out() &&
            (!dynamic_pending_cloud_ || roi_handoff_pending_);
          cargo_y_limited_ = request->data;
          ++roi_revision_;
          roi_handoff_pending_ = continuous;
          dynamic_pending_cloud_ = detection_enabled_;
          publish();
          if (editor_enabled()) {refresh_editor_markers();}
        }
        response->success = true;
        response->message = "Cargo Y limit applied";
      });
    status_.header.frame_id = expected_frame_;
    invalidate();
    publish();

    if (editor_enabled()) {
      pointcloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        "~/pointcloud", rclcpp::SensorDataQoS().keep_last(1));
      roi_marker_pub_ = create_publisher<visualization_msgs::msg::Marker>(
        "~/roi_marker", qos);
      roi_state_pub_ = create_publisher<RoiState>("~/roi_state", qos);
      rois_pub_ = create_publisher<RoiCollection>("~/roi_collection", qos);
      detector_config_pub_ = create_publisher<DetectorConfig>("~/detector_config", qos);
      apply_config_service_ = create_service<ApplyDetectorConfig>("~/apply_detector_config",
        [this](const std::shared_ptr<ApplyDetectorConfig::Request> request,
          std::shared_ptr<ApplyDetectorConfig::Response> response) {
          response->success = apply_detector_config(*request, response->message);
          response->config = config_message();
        });
      set_roi_service_ = create_service<SetRoiBoundary>("~/set_roi_boundary",
        [this](const std::shared_ptr<SetRoiBoundary::Request> request,
          std::shared_ptr<SetRoiBoundary::Response> response) {
          response->success = update_boundary(request->boundary, request->value, response->message);
          response->roi = roi_message();
        });
      manage_rois_service_ = create_service<ManageRois>("~/manage_rois",
        [this](const std::shared_ptr<ManageRois::Request> request,
          std::shared_ptr<ManageRois::Response> response) {
          response->success = manage_rois(*request, response->message);
          response->collection = collection_message();
        });
      save_roi_service_ = create_service<std_srvs::srv::Trigger>("~/save_roi",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
          std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
          response->success = save_roi(response->message);
        });
      reset_roi_service_ = create_service<std_srvs::srv::Trigger>("~/reset_roi",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
          std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
          response->success = reset_roi(response->message);
        });
      if (enable_roi_editor_) {
        interactive_server_ = std::make_shared<interactive_markers::InteractiveMarkerServer>(
          std::string(get_fully_qualified_name()) + "/roi_editor", this);
        menu_handler_.insert("Save ROI to YAML", std::bind(
            &Mid360ObstacleNode::save_menu_callback, this, std::placeholders::_1));
        menu_handler_.insert("Reload ROI from startup values", std::bind(
            &Mid360ObstacleNode::reload_menu_callback, this, std::placeholders::_1));
      }
      refresh_editor_markers();
    }

    subscription_ = create_subscription<livox_ros_driver2::msg::CustomMsg>(
      input_topic_, rclcpp::SensorDataQoS().keep_last(1),
      [this](livox_ros_driver2::msg::CustomMsg::ConstSharedPtr cloud) {process(*cloud);});
    timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {
      publish();
    });
    RCLCPP_INFO(get_logger(),
      "Listening to %s (CustomMsg); cluster distance %.3f m, min diagonal %.3f m%s",
      input_topic_.c_str(), cluster_config_.distance, cluster_config_.min_diagonal,
      enable_roi_editor_ ? "; ROI editor enabled" : "");
    RCLCPP_INFO(get_logger(), "Detection %s; control via %s/enable_detection (Bool)",
      detection_enabled_ ? "enabled" : "paused", get_fully_qualified_name());
  }

private:
  using RoiState = mid360_obstacle_avoidance::msg::RoiState;
  using RoiCollection = mid360_obstacle_avoidance::msg::RoiCollection;
  using SetRoiBoundary = mid360_obstacle_avoidance::srv::SetRoiBoundary;
  using ManageRois = mid360_obstacle_avoidance::srv::ManageRois;
  using DetectorConfig = mid360_obstacle_avoidance::msg::DetectorConfig;
  using ApplyDetectorConfig = mid360_obstacle_avoidance::srv::ApplyDetectorConfig;
  using Settings = mid360_obstacle_avoidance::DetectorSettings;
  bool editor_enabled() const {return enable_roi_editor_ || enable_web_editor_;}

  using RoiBounds = mid360_obstacle_avoidance::RoiBounds;
  using LoadingMessage = mid360_obstacle_avoidance::msg::LoadingRoiContext;
  using PoseMessage = mid360_obstacle_avoidance::msg::VehiclePoseInput;
  using DynamicState = mid360_obstacle_avoidance::msg::DynamicRoiState;
  using DetectionState = mid360_obstacle_avoidance::msg::SecondBoxDetectionState;
  using DynamicMode = mid360_obstacle_avoidance::srv::SetDynamicRoiMode;
  using Clock = std::chrono::steady_clock;
  static double monotonic() {return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();}

  std::vector<RoiBounds> effective_rois() const
  {
    auto result=locked_rois();
    result.front().max_x=dynamic_result_.effective;
    if (cargo_y_limited_) {result.front().max_y = 0.05;}
    return result;
  }

  void update_dynamic(bool new_cloud=false)
  {
    dynamic_.set_external_fault((count_publishers(std::string(get_fully_qualified_name())+"/loading_context") > 1 ||
      count_publishers(std::string(get_fully_qualified_name())+"/vehicle_pose") > 1));
    const auto previous=dynamic_result_;
    dynamic_result_=dynamic_.evaluate(locked_roi(), monotonic());
    const bool using_motion=dynamic_.enabled && !dynamic_.direct_pose() && dynamic_.context.box==2 && dynamic_.context.phase=="loading";
    const auto motion_fault=using_motion ? motion_.health(monotonic(),
      count_publishers(std::string(get_fully_qualified_name())+"/second_box_motion")>1) : std::string{};
    if (!new_cloud && !dynamic_.direct_pose() && dynamic_.enabled && dynamic_result_.mode=="dynamic" &&
        !previous.fault && !dynamic_pending_cloud_ && applied_config_revision_==roi_revision_ &&
        (previous.mode=="dynamic" || previous.mode=="conservative")) {
      dynamic_result_=previous;
    }
    if (!motion_fault.empty()) {
      dynamic_result_.fault=true;dynamic_result_.valid=false;
      dynamic_result_.mode="fault";dynamic_result_.reason=motion_fault;
    }
    if (new_cloud) {motion_result_={};}
    if (new_cloud && using_motion && motion_cloud_received_wall_>0) {
      const auto estimate=motion_.query(motion_cloud_stamp_,monotonic(),now().seconds(),
        count_publishers(std::string(get_fully_qualified_name())+"/second_box_motion")>1,
        motion_cloud_span_, motion_cloud_clock_ok_, motion_cloud_received_wall_);
      motion_result_=estimate;
      if (estimate.active) {
        if (!estimate.valid) {
          dynamic_result_.fault=true; dynamic_result_.valid=false;
          dynamic_result_.mode="fault"; dynamic_result_.reason=estimate.reason;
        } else if (!dynamic_result_.fault) {
          if (estimate.conservative) {
            dynamic_result_.mode="conservative";
            dynamic_result_.reason=estimate.reason;
            dynamic_result_.effective=2.205;
            dynamic_result_.distance=std::isfinite(previous.distance) ? previous.distance : dynamic_result_.distance;
            dynamic_result_.calculated=dynamic_result_.effective;
          } else {
          dynamic_result_.distance=estimate.distance;
          dynamic_result_.calculated=mid360_obstacle_avoidance::second_box_dynamic_x(
            estimate.distance,dynamic_.config.lower+dynamic_.config.extension);
          auto candidate=locked_roi(); candidate.max_x=dynamic_result_.calculated;
          std::string error;
          if (!mid360_obstacle_avoidance::validate_roi_bounds(candidate,error)) {
            dynamic_result_.fault=true; dynamic_result_.valid=false;
            dynamic_result_.mode="fault"; dynamic_result_.reason=error;
          } else {dynamic_result_.effective=dynamic_result_.calculated;}
          }
        }
      }
    }
    if ((previous.fault && !dynamic_result_.fault) ||
      (dynamic_.enabled && previous.mode!=dynamic_result_.mode &&
      (previous.mode=="fixed" || dynamic_result_.mode=="fixed"))) {
      dynamic_pending_cloud_=true;
    }
    if (dynamic_.enabled && dynamic_.minimum_mode() && previous.mode != dynamic_result_.mode) {
      if (!dynamic_pending_cloud_ && status_.data_valid && !cloud_timed_out()) {
        roi_handoff_pending_=true;
      }
      dynamic_pending_cloud_=true;
    }
  }

  DynamicState dynamic_message() const
  {
    DynamicState m;
    m.header.frame_id=expected_frame_; m.header.stamp=now();
    m.enabled=dynamic_.enabled; m.geometry_verified=dynamic_.config.geometry_verified;
    m.direct_pose=dynamic_.direct_pose(); m.holding_pose=dynamic_.holding_pose(monotonic());
    m.pose_semantics_verified=dynamic_.config.pose_semantics_verified;
    m.mode=dynamic_result_.mode; m.fault=dynamic_result_.fault;
    m.evaluation_valid=dynamic_result_.valid && !dynamic_pending_cloud_;
    m.motion_health=dynamic_result_.fault ? "fault" : dynamic_result_.mode=="conservative" ? "conservative" : "normal";
    m.remaining_valid=m.evaluation_valid && dynamic_result_.mode!="conservative" &&
      dynamic_result_.mode!="held";
    m.reason=dynamic_result_.reason; m.session_id=dynamic_.context.session;
    m.target_version=dynamic_.context.version; m.box_index=dynamic_.context.box;
    m.phase=dynamic_.context.phase; m.map_id=dynamic_.context.map;
    m.calculated_max_x=dynamic_result_.calculated;
    m.remaining_distance=dynamic_result_.distance; m.manual_max_x=locked_roi().max_x;
    m.effective_max_x=dynamic_result_.effective; m.lower_bound=dynamic_.config.lower;
    if (dynamic_.context.box == 2) {m.lower_bound=1.52;}
    m.extension=dynamic_.context.box == 2 ? dynamic_.config.lower+dynamic_.config.extension-1.52 : dynamic_.config.extension;
    m.interpolation_distance=dynamic_.context.box == 2 ? m.extension : dynamic_.config.interpolation;
    m.context_age=dynamic_.context_at<0 ? std::numeric_limits<double>::infinity() : monotonic()-dynamic_.context_at;
    m.pose_age=dynamic_.pose_at<0 ? std::numeric_limits<double>::infinity() : monotonic()-dynamic_.pose_at;
    m.config_revision=roi_revision_; m.effective_sequence=dynamic_.sequence;
    m.effective_rois=collection_message();
    return m;
  }
  using Status = mid360_obstacle_avoidance::msg::ObstacleStatus;
  using Feedback = visualization_msgs::msg::InteractiveMarkerFeedback;

  template<typename T>
  T parameter(const std::string & name, const T & value)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    return declare_parameter<T>(name, value, descriptor);
  }

  mid360_obstacle_avoidance::RoiBounds current_roi() const
  {
    return {min_x_, max_x_, min_y_, max_y_, min_z_, max_z_};
  }

  mid360_obstacle_avoidance::RoiBounds locked_roi() const
  {
    std::lock_guard<std::mutex> lock(roi_mutex_);
    return current_roi();
  }

  std::vector<RoiBounds> locked_rois() const
  {
    std::lock_guard<std::mutex> lock(roi_mutex_);
    std::vector<RoiBounds> result{current_roi()};
    result.insert(result.end(), extra_rois_.begin(), extra_rois_.end());
    return result;
  }

  Settings locked_settings() const
  {
    std::lock_guard<std::mutex> lock(roi_mutex_);
    return {current_roi(), cluster_config_, timeout_};
  }

  bool cloud_timed_out() const
  {
    const auto reference = detection_enabled_ ? std::max(last_cloud_, enabled_since_) : last_cloud_;
    return std::chrono::duration<double>(Clock::now() - reference).count() >=
      locked_settings().timeout;
  }

  void validate_parameters() const
  {
    cluster_config_.validate();
    std::string roi_error;
    if (!mid360_obstacle_avoidance::validate_roi_bounds(current_roi(), roi_error)) {
      throw std::invalid_argument("Invalid configuration: " + roi_error);
    }
    for (const auto value : {min_x_, max_x_, min_y_, max_y_, min_z_, max_z_, timeout_}) {
      if (!std::isfinite(value)) {
        throw std::invalid_argument("Invalid configuration: ROI and timeout must be finite");
      }
    }
    if (input_topic_.empty() || expected_frame_.empty() ||
      timeout_ <= 0.0 ||
      min_points_ < 1 || min_points_ > std::numeric_limits<uint32_t>::max())
    {
      throw std::invalid_argument(
              "Invalid configuration: require nonempty topic/frame, ordered ROI with "
              "at least 0.01 m per axis, timeout > 0 and 1 <= min_obstacle_points <= UINT32_MAX");
    }
    if (editor_enabled() &&
      (roi_config_file_.empty() || !std::filesystem::u8path(roi_config_file_).is_absolute()))
    {
      throw std::invalid_argument(
              "Invalid configuration: an absolute roi_config_file is required for the ROI editor");
    }
    for (const auto bound : {min_x_, max_x_, min_y_, max_y_, min_z_, max_z_}) {
      if (std::abs(bound) > std::numeric_limits<float>::max()) {
        throw std::invalid_argument("Invalid configuration: ROI must fit float32 coordinates");
      }
      mid360_obstacle_avoidance::detail::cell_coordinate(
        static_cast<float>(bound), cluster_config_.distance);
    }
    for (const auto & roi : extra_rois_) {
      Settings{roi, cluster_config_, timeout_}.validate();
    }
  }

  void clear_detection_result()
  {
    status_.obstacle_detected = false;
    status_.stop_required = false;
    status_.nearest_distance = std::numeric_limits<float>::quiet_NaN();
    status_.obstacle_points = 0;
    status_.stop_zone_points = 0;
  }

  void invalidate()
  {
    status_.data_valid = false;
    clear_detection_result();
  }

  void set_detection_enabled(bool enabled)
  {
    if (enabled == detection_enabled_) {
      return;
    }
    detection_enabled_ = enabled;
    // Preserve input health, but never reuse a result from before the transition.
    // Start a new acquisition window only on false -> true, never on repeated true.
    if (enabled) {
      enabled_since_ = Clock::now();
    }
    clear_detection_result();
    publish();
    RCLCPP_INFO(get_logger(), "Detection %s", enabled ? "enabled; waiting for a fresh cloud" :
      "paused; no stop request");
  }

  void process(const livox_ros_driver2::msg::CustomMsg & cloud)
  {
    const auto processing_start = Clock::now();
    struct TimingScope {std::function<void()> finish; ~TimingScope() {if (finish) {finish();}}};
    TimingScope timing_scope{timing_enabled_ ? std::function<void()>([this, &cloud, processing_start]() {
      std::ostringstream out; out.precision(17);
      out << "{\"stage\":\"cloud_processed\",\"sec\":" << cloud.header.stamp.sec
          << ",\"nanosec\":" << cloud.header.stamp.nanosec
          << ",\"started\":" << std::chrono::duration<double>(processing_start.time_since_epoch()).count()
          << ",\"at\":" << monotonic() << "}";
      std_msgs::msg::String event; event.data=out.str(); timing_pub_->publish(event);
    }) : std::function<void()>()};
    motion_cloud_received_wall_=now().seconds();
    motion_cloud_stamp_=cloud.header.stamp.sec+cloud.header.stamp.nanosec*1e-9;
    motion_cloud_max_offset_=0;
    for(const auto & p:cloud.points) {
      motion_cloud_max_offset_=std::max(motion_cloud_max_offset_,p.offset_time);
    }
    motion_cloud_span_=motion_cloud_max_offset_*1e-9;
    motion_cloud_clock_ok_=std::abs(cloud.timebase*1e-9-motion_cloud_stamp_)<1e-6;
    status_.header = cloud.header;
    invalidate();
    if (cloud.header.frame_id != expected_frame_ || cloud.points.empty() ||
      cloud.point_num != cloud.points.size())
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "Invalid cloud: check expected_frame, point_num and nonempty points; detection %s",
        detection_enabled_ ? "enabled; timeout monitoring active" : "paused");
      publish();
      return;
    }

    if (std::any_of(cloud.points.begin(),cloud.points.end(), [](const auto & p) {
      return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
             (p.x!=0 || p.y!=0 || p.z!=0);
    })) {dynamic_.confirm_cloud(locked_roi(),monotonic(),motion_.immediate() &&
          dynamic_.context.box==2 && dynamic_.context.phase=="loading");}
    update_dynamic(true);
    applied_config_revision_=roi_revision_;
    const auto settings = locked_settings();
    const auto rois = effective_rois();
    // Retain the values actually used for cropping this cloud. Later callbacks
    // and heartbeat publications may update the current dynamic result.
    const auto applied_dynamic=dynamic_result_;
    const auto applied_motion=motion_result_;
    bool has_valid_return = false;
    std::vector<std::vector<mid360_obstacle_avoidance::RoiPoint>> roi_points(rois.size());
    std::vector<std::vector<std::size_t>> original_indices(rois.size());
    std::vector<mid360_obstacle_avoidance::RoiPoint> visual_points;
    std::vector<std::size_t> visual_indices;
    std::vector<bool> visual_accepted(editor_enabled() ? cloud.points.size() : 0, false);
    if (detection_enabled_) {
      for (auto & points : roi_points) {points.reserve(cloud.points.size() / rois.size());}
    }
    if (editor_enabled()) {
      visual_points.reserve(cloud.points.size());
    }
    for (std::size_t input_index = 0; input_index < cloud.points.size(); ++input_index) {
      const auto & point = cloud.points[input_index];
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z) ||
        (point.x == 0.0F && point.y == 0.0F && point.z == 0.0F))
      {
        continue;
      }
      has_valid_return = true;
      const mid360_obstacle_avoidance::RoiPoint value{point.x, point.y, point.z};
      if (editor_enabled()) {
        visual_points.push_back(value);
        visual_indices.push_back(input_index);
      }
      if (!detection_enabled_) {
        continue;
      }
      for (std::size_t i = 0; i < rois.size(); ++i) {
        if (mid360_obstacle_avoidance::contains(rois[i], point.x, point.y, point.z)) {
          roi_points[i].push_back(value);
          if (rois.size() > 1 || editor_enabled()) {original_indices[i].push_back(input_index);}
        }
      }
    }

    if (has_valid_return) {
      last_cloud_ = processing_start;
      has_valid_cloud_ = true;
      status_.data_valid = true;
      dynamic_pending_cloud_=false;
      roi_handoff_pending_=false;
      if (detection_enabled_) {
        std::ostringstream diagnostics;
        diagnostics.precision(9);
        diagnostics << "{\"sensor\":\"" << get_name() << "\",\"stamp_sec\":"
                    << cloud.header.stamp.sec << ",\"stamp_nanosec\":" << cloud.header.stamp.nanosec
                    << ",\"rois\":[";
        std::vector<bool> accepted(rois.size() > 1 ? cloud.points.size() : 0, false);
        std::size_t count = 0;
        float nearest = std::numeric_limits<float>::infinity();
        for (std::size_t i = 0; i < rois.size(); ++i) {
          const auto result = mid360_obstacle_avoidance::detect_clusters(
            roi_points[i], settings.cluster, true);
          const auto & r = rois[i];
          if (i) {diagnostics << ',';}
          diagnostics << "{\"index\":" << i + 1 << ",\"bounds\":[" << r.min_x << ',' << r.max_x
                      << ',' << r.min_y << ',' << r.max_y << ',' << r.min_z << ',' << r.max_z
                      << "],\"accepted_points\":" << result.accepted_points
                      << ",\"cluster_count\":" << result.cluster_count
                      << ",\"clusters_truncated\":" << (result.cluster_count > result.clusters.size() ? "true" : "false")
                      << ",\"clusters\":[";
          for (std::size_t j = 0; j < std::min<std::size_t>(result.clusters.size(), 8); ++j) {
            const auto & c = result.clusters[j];
            if (j) {diagnostics << ',';}
            diagnostics << "{\"points\":" << c.points << ",\"min\":[" << c.minimum.x << ','
                        << c.minimum.y << ',' << c.minimum.z << "],\"max\":[" << c.maximum.x
                        << ',' << c.maximum.y << ',' << c.maximum.z << "]}";
          }
          diagnostics << "],\"sample_truncated\":" <<
            (result.accepted_indices.size() > 64 ? "true" : "false") << ",\"accepted_sample\":[";
          for (std::size_t j = 0; j < std::min<std::size_t>(result.accepted_indices.size(), 64); ++j) {
            const auto & p = roi_points[i][result.accepted_indices[j]];
            if (j) {diagnostics << ',';}
            diagnostics << '[' << p.x << ',' << p.y << ',' << p.z << ']';
          }
          diagnostics << "]}";
          nearest = std::min(nearest, result.nearest);
          if (editor_enabled()) {
            for (const auto index : result.accepted_indices) {visual_accepted[original_indices[i][index]] = true;}
          }
          if (rois.size() == 1) {count = result.accepted_points;}
          else for (const auto index : result.accepted_indices) {accepted[original_indices[i][index]] = true;}
        }
        if (rois.size() > 1) {count = std::count(accepted.begin(), accepted.end(), true);}
        status_.nearest_distance = nearest;
        status_.obstacle_points = static_cast<uint32_t>(count);
        status_.stop_zone_points = status_.obstacle_points;
        status_.obstacle_detected = count > 0;
        status_.stop_required = status_.obstacle_detected;
        diagnostics << "]}";
        std_msgs::msg::String diagnostic_message;
        diagnostic_message.data = diagnostics.str();
        roi_diagnostics_pub_->publish(diagnostic_message);
        dynamic_.record_applied(applied_dynamic, rois.front().max_x);
        detection_snapshot_.valid=!applied_dynamic.fault && applied_dynamic.valid;
        detection_snapshot_.remaining_valid=detection_snapshot_.valid && !applied_motion.conservative &&
          applied_dynamic.mode!="conservative" && applied_dynamic.mode!="held";
        detection_snapshot_.header=cloud.header;
        detection_snapshot_.session_id=dynamic_.context.session;
        detection_snapshot_.target_version=dynamic_.context.version;
        detection_snapshot_.map_id=dynamic_.context.map;
        detection_snapshot_.position_source=applied_dynamic.mode=="held" ? "held" :
          applied_dynamic.mode=="conservative" ? "conservative_fixed" :
          applied_motion.active ? "wheel_compensated" : dynamic_.enabled ? "map" : "fixed";
        detection_snapshot_.motion_source=applied_motion.source;
        detection_snapshot_.motion_sequence=applied_motion.sequence;
        detection_snapshot_.remaining_distance=applied_dynamic.distance;
        detection_snapshot_.max_x=rois.front().max_x;
        detection_snapshot_.uncertainty_m=applied_motion.uncertainty;
        detection_snapshot_.timebase=cloud.timebase;
        detection_snapshot_.cloud_span_s=motion_cloud_span_;
        detection_snapshot_.max_offset_ns=motion_cloud_max_offset_;
        detection_snapshot_.header_timebase_agree=motion_cloud_clock_ok_;
      }
    } else {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "Cloud contains no finite, nonzero returns; detection %s",
        detection_enabled_ ? "enabled; timeout monitoring active" : "paused");
    }
    if (editor_enabled()) {
      publish_pointcloud(cloud.header, visual_points, visual_indices, visual_accepted);
    }
    publish();
    RCLCPP_DEBUG(get_logger(), "cloud_processing_us=%.3f points=%zu editor=%d",
      std::chrono::duration<double, std::micro>(Clock::now() - processing_start).count(),
      cloud.points.size(), editor_enabled());
  }

  void publish_pointcloud(
    const std_msgs::msg::Header & header,
    const std::vector<mid360_obstacle_avoidance::RoiPoint> & points,
    const std::vector<std::size_t> & original_indices, const std::vector<bool> & accepted)
  {
    sensor_msgs::msg::PointCloud2 message;
    message.header = header;
    message.header.frame_id = expected_frame_;
    message.height = 1;
    message.is_dense = true;
    sensor_msgs::PointCloud2Modifier modifier(message);
    modifier.setPointCloud2Fields(4, "x", 1, sensor_msgs::msg::PointField::FLOAT32,
      "y", 1, sensor_msgs::msg::PointField::FLOAT32, "z", 1, sensor_msgs::msg::PointField::FLOAT32,
      "obstacle", 1, sensor_msgs::msg::PointField::FLOAT32);
    modifier.resize(points.size());
    if (points.empty()) {
      pointcloud_pub_->publish(message);
      return;
    }
    sensor_msgs::PointCloud2Iterator<float> x(message, "x");
    sensor_msgs::PointCloud2Iterator<float> y(message, "y");
    sensor_msgs::PointCloud2Iterator<float> z(message, "z");
    sensor_msgs::PointCloud2Iterator<float> obstacle(message, "obstacle");
    std::size_t index = 0;
    for (const auto & point : points) {
      *obstacle = accepted[original_indices[index++]] ? 1.0F : 0.0F;
      ++obstacle;
      *x = point.x;
      *y = point.y;
      *z = point.z;
      ++x;
      ++y;
      ++z;
    }
    pointcloud_pub_->publish(message);
  }

  visualization_msgs::msg::Marker make_roi_marker(const RoiBounds & roi) const
  {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = expected_frame_;
    marker.ns = "roi_editor";
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::CUBE;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.position.x = (roi.min_x + roi.max_x) / 2.0;
    marker.pose.position.y = (roi.min_y + roi.max_y) / 2.0;
    marker.pose.position.z = (roi.min_z + roi.max_z) / 2.0;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = roi.max_x - roi.min_x;
    marker.scale.y = roi.max_y - roi.min_y;
    marker.scale.z = roi.max_z - roi.min_z;
    marker.color.r = 0.1F;
    marker.color.g = 0.8F;
    marker.color.b = 1.0F;
    marker.color.a = 0.22F;
    return marker;
  }

  visualization_msgs::msg::InteractiveMarker make_menu_marker(const RoiBounds & roi) const
  {
    visualization_msgs::msg::InteractiveMarker marker;
    marker.header.frame_id = expected_frame_;
    marker.name = "roi_editor_menu";
    marker.description = "ROI menu";
    marker.scale = 0.25F;
    marker.pose.position.x = (roi.min_x + roi.max_x) / 2.0;
    marker.pose.position.y = (roi.min_y + roi.max_y) / 2.0;
    marker.pose.position.z = (roi.min_z + roi.max_z) / 2.0;
    marker.pose.orientation.w = 1.0;
    visualization_msgs::msg::InteractiveMarkerControl control;
    control.name = "menu";
    control.interaction_mode = visualization_msgs::msg::InteractiveMarkerControl::MENU;
    control.always_visible = true;
    visualization_msgs::msg::Marker sphere;
    sphere.type = visualization_msgs::msg::Marker::SPHERE;
    sphere.pose.orientation.w = 1.0;
    sphere.scale.x = 0.06;
    sphere.scale.y = 0.06;
    sphere.scale.z = 0.06;
    sphere.color.r = 1.0F;
    sphere.color.g = 0.8F;
    sphere.color.b = 0.1F;
    sphere.color.a = 1.0F;
    control.markers.push_back(sphere);
    marker.controls.push_back(control);
    return marker;
  }

  visualization_msgs::msg::InteractiveMarker make_handle(
    const std::string & name, const geometry_msgs::msg::Point & position,
    bool x_axis, bool y_axis, bool z_axis) const
  {
    visualization_msgs::msg::InteractiveMarker marker;
    marker.header.frame_id = expected_frame_;
    marker.name = name;
    marker.description = name;
    marker.scale = 0.25F;
    marker.pose.position = position;
    marker.pose.orientation.w = 1.0;
    visualization_msgs::msg::InteractiveMarkerControl control;
    control.name = "move";
    control.interaction_mode = visualization_msgs::msg::InteractiveMarkerControl::MOVE_AXIS;
    control.orientation_mode = visualization_msgs::msg::InteractiveMarkerControl::FIXED;
    control.always_visible = true;
    if (x_axis) {
      control.orientation.w = 1.0;
    } else if (y_axis) {
      control.orientation.z = 0.70710678;
      control.orientation.w = 0.70710678;
    } else {
      control.orientation.y = -0.70710678;
      control.orientation.w = 0.70710678;
    }
    visualization_msgs::msg::Marker sphere;
    sphere.type = visualization_msgs::msg::Marker::SPHERE;
    sphere.pose.orientation.w = 1.0;
    sphere.scale.x = 0.08;
    sphere.scale.y = 0.08;
    sphere.scale.z = 0.08;
    sphere.color.r = x_axis ? 1.0F : 0.2F;
    sphere.color.g = y_axis ? 1.0F : 0.2F;
    sphere.color.b = z_axis ? 1.0F : 0.2F;
    sphere.color.a = 1.0F;
    control.markers.push_back(sphere);
    marker.controls.push_back(control);
    return marker;
  }

  void refresh_editor_markers()
  {
    const auto roi = effective_rois().front();
    roi_marker_pub_->publish(make_roi_marker(roi));
    roi_state_pub_->publish(roi_message());
    rois_pub_->publish(collection_message());
    detector_config_pub_->publish(config_message());
    if (!interactive_server_) {return;}
    const auto center = make_menu_marker(roi);
    visualization_msgs::msg::InteractiveMarker existing;
    if (interactive_server_->get(center.name, existing)) {
      interactive_server_->setPose(center.name, center.pose, center.header);
    } else {
      interactive_server_->insert(center);
      menu_handler_.apply(*interactive_server_, center.name);
    }
    geometry_msgs::msg::Point point;
    point.x = roi.min_x;
    point.y = (roi.min_y + roi.max_y) / 2.0;
    point.z = (roi.min_z + roi.max_z) / 2.0;
    insert_handle(make_handle("roi_min_x", point, true, false, false));
    point.x = roi.max_x;
    insert_handle(make_handle("roi_max_x", point, true, false, false));
    point.x = (roi.min_x + roi.max_x) / 2.0;
    point.y = roi.min_y;
    insert_handle(make_handle("roi_min_y", point, false, true, false));
    point.y = roi.max_y;
    insert_handle(make_handle("roi_max_y", point, false, true, false));
    point.y = (roi.min_y + roi.max_y) / 2.0;
    point.z = roi.min_z;
    insert_handle(make_handle("roi_min_z", point, false, false, true));
    point.z = roi.max_z;
    insert_handle(make_handle("roi_max_z", point, false, false, true));
    interactive_server_->applyChanges();
  }

  void insert_handle(const visualization_msgs::msg::InteractiveMarker & marker)
  {
    visualization_msgs::msg::InteractiveMarker existing;
    if (interactive_server_->get(marker.name, existing)) {
      interactive_server_->setPose(marker.name, marker.pose, marker.header);
    } else {
      interactive_server_->insert(marker, std::bind(
          &Mid360ObstacleNode::marker_feedback, this, std::placeholders::_1));
    }
  }

  void marker_feedback(const Feedback::ConstSharedPtr feedback)
  {
    if (feedback->event_type != Feedback::POSE_UPDATE &&
      feedback->event_type != Feedback::MOUSE_UP)
    {
      return;
    }
    if (feedback->header.frame_id != expected_frame_) {
      RCLCPP_WARN(get_logger(), "Ignoring ROI feedback in an unexpected frame");
      refresh_editor_markers();
      return;
    }
    const auto & name = feedback->marker_name;
    const auto & position = feedback->pose.position;
    const double coordinate = name == "roi_min_x" || name == "roi_max_x" ? position.x :
      (name == "roi_min_y" || name == "roi_max_y" ? position.y : position.z);
    std::string error;
    if (!update_boundary(name, coordinate, error)) {
      RCLCPP_WARN(get_logger(), "Ignoring invalid ROI feedback: %s", error.c_str());
      refresh_editor_markers();
    }
  }

  RoiState roi_message() const
  {
    const auto settings = locked_settings();
    const auto roi = effective_rois().front();
    RoiState message;
    message.header.frame_id = expected_frame_;
    message.header.stamp = now();
    message.min_x = roi.min_x; message.max_x = roi.max_x;
    message.min_y = roi.min_y; message.max_y = roi.max_y;
    message.min_z = roi.min_z; message.max_z = roi.max_z;
    message.cloud_timeout = settings.timeout;
    message.revision = roi_revision_;
    return message;
  }

  RoiCollection collection_message() const
  {
    RoiCollection collection;
    collection.header.frame_id = expected_frame_;
    collection.header.stamp = now();
    collection.revision = roi_revision_;
    for (const auto & roi : effective_rois()) {
      RoiState state;
      state.header = collection.header;
      state.min_x = roi.min_x; state.max_x = roi.max_x;
      state.min_y = roi.min_y; state.max_y = roi.max_y;
      state.min_z = roi.min_z; state.max_z = roi.max_z;
      state.cloud_timeout = timeout_;
      state.revision = roi_revision_;
      collection.rois.push_back(state);
    }
    return collection;
  }

  void add_dynamic_yaml(mid360_obstacle_avoidance::YamlNumbers & values) const
  {
    if (!dynamic_yaml_needed_) {return;}
    values.emplace_back("dynamic_roi_lower_bound", mid360_obstacle_avoidance::format_yaml_number(dynamic_.config.lower));
    values.emplace_back("dynamic_roi_extension", mid360_obstacle_avoidance::format_yaml_number(dynamic_.config.extension));
    values.emplace_back("dynamic_roi_interpolation_distance", mid360_obstacle_avoidance::format_yaml_number(dynamic_.config.interpolation));
  }

  void add_extra_yaml(mid360_obstacle_avoidance::YamlNumbers & values) const
  {
    if (extra_key_needed_) {
      values.emplace_back("extra_roi_boxes", "'" +
        mid360_obstacle_avoidance::encode_extra_rois(locked_rois()) + "'");
    }
  }

  bool manage_rois(const ManageRois::Request & request, std::string & message)
  {
    if (request.expected_revision != roi_revision_) {
      message = "ROI changed elsewhere; refresh and retry";
      return false;
    }
    auto rois = locked_rois();
    if (cargo_y_limited_ && request.index == 0 &&
      (request.action == "delete" || (request.action == "set" &&
      (request.boundary == "roi_min_y" || request.boundary == "roi_max_y"))))
    {
      message = "ROI 1 Y bounds are controlled by the loading task";
      return false;
    }
    if (dynamic_.enabled && request.index == 0 &&
      (request.action=="delete" || (request.action=="set" && request.boundary=="roi_max_x"))) {
      message="Disable dynamic ROI before editing max_x or deleting ROI 1"; return false;
    }
    if (dynamic_.enabled && request.index==0 && request.action=="set" &&
      request.boundary=="roi_min_x" && request.value > std::min(dynamic_.config.lower, 1.52)-mid360_obstacle_avoidance::kMinRoiExtent) {
      message="min_x must leave 0.01 m below the dynamic lower bound"; return false;
    }
    if (request.index >= rois.size()) {message = "Invalid ROI index"; return false;}
    if (request.action == "add") {
      if (rois.size() >= mid360_obstacle_avoidance::kMaxRoiCount) {
        message = "At most eight ROI regions are supported"; return false;
      }
      rois.push_back(rois[request.index]);
    } else if (request.action == "delete") {
      if (rois.size() == 1) {message = "At least one ROI is required"; return false;}
      rois.erase(rois.begin() + request.index);
    } else if (request.action == "set") {
      if (!mid360_obstacle_avoidance::move_roi_boundary(
          rois[request.index], request.boundary, request.value, message)) {return false;}
    } else {message = "Unknown ROI action"; return false;}
    auto settings = locked_settings();
    try {
      for (const auto & roi : rois) {settings.roi = roi; settings.validate();}
    } catch (const std::exception & error) {message = error.what(); return false;}
    {
      std::lock_guard<std::mutex> lock(roi_mutex_);
      const auto & first = rois.front();
      min_x_ = first.min_x; max_x_ = first.max_x;
      min_y_ = first.min_y; max_y_ = first.max_y;
      min_z_ = first.min_z; max_z_ = first.max_z;
      extra_rois_.assign(rois.begin()+1, rois.end());
      extra_key_needed_ = extra_key_needed_ || !extra_rois_.empty();
      ++roi_revision_;
    }
    clear_detection_result();
    publish();
    refresh_editor_markers();
    message = "ROI updated in memory (not saved)";
    return true;
  }

  DetectorConfig config_message() const
  {
    const auto settings = locked_settings();
    DetectorConfig message;
    message.header.frame_id = expected_frame_;
    message.header.stamp = now();
    message.roi_min_x = settings.roi.min_x; message.roi_max_x = dynamic_result_.effective;
    message.roi_min_y = settings.roi.min_y; message.roi_max_y = settings.roi.max_y;
    message.roi_min_z = settings.roi.min_z; message.roi_max_z = settings.roi.max_z;
    message.cluster_distance_threshold = settings.cluster.distance;
    message.min_obstacle_points = static_cast<uint32_t>(settings.cluster.min_points);
    message.min_cluster_diagonal = settings.cluster.min_diagonal;
    message.min_cluster_volume = settings.cluster.min_volume;
    message.cloud_timeout = settings.timeout;
    message.revision = roi_revision_;
    return message;
  }

  bool apply_detector_config(const ApplyDetectorConfig::Request & request, std::string & message)
  {
    // All callbacks use the default mutually exclusive group. Persistence and
    // commit are serialized with ROI edits; frames take one settings snapshot.
    auto candidate = locked_settings();
    candidate.cluster.distance = request.cluster_distance_threshold;
    candidate.cluster.min_points = request.min_obstacle_points;
    candidate.cluster.min_diagonal = request.min_cluster_diagonal;
    candidate.cluster.min_volume = request.min_cluster_volume;
    candidate.timeout = request.cloud_timeout;
    try {
      candidate.validate();
      if (dynamic_.enabled) {
        auto check=candidate;
        for (double boundary : {dynamic_.config.lower, 1.52, dynamic_.config.lower+dynamic_.config.extension}) {
          check.roi.max_x=boundary; check.validate();
        }
      }
      for (const auto & roi : locked_rois()) {auto check = candidate; check.roi = roi; check.validate();}
      auto values = mid360_obstacle_avoidance::roi_yaml_values(candidate.roi);
      add_extra_yaml(values);
      add_dynamic_yaml(values);
      values.emplace_back("cluster_distance_threshold",
        mid360_obstacle_avoidance::format_yaml_number(candidate.cluster.distance));
      values.emplace_back("min_obstacle_points", std::to_string(candidate.cluster.min_points));
      values.emplace_back("min_cluster_diagonal",
        mid360_obstacle_avoidance::format_yaml_number(candidate.cluster.min_diagonal));
      values.emplace_back("min_cluster_volume",
        mid360_obstacle_avoidance::format_yaml_number(candidate.cluster.min_volume));
      values.emplace_back("cloud_timeout",
        mid360_obstacle_avoidance::format_yaml_number(candidate.timeout));
      if (!mid360_obstacle_avoidance::save_numeric_to_yaml(
          roi_config_file_, values, message, get_fully_qualified_name())) {
        RCLCPP_ERROR(get_logger(), "Cannot apply detector configuration: %s", message.c_str());
        return false;
      }
    } catch (const std::exception & exception) {
      message = exception.what();
      return false;
    }
    bool changed;
    {
      std::lock_guard<std::mutex> lock(roi_mutex_);
      changed = cluster_config_.distance != candidate.cluster.distance ||
        cluster_config_.min_points != candidate.cluster.min_points ||
        cluster_config_.min_diagonal != candidate.cluster.min_diagonal ||
        cluster_config_.min_volume != candidate.cluster.min_volume || timeout_ != candidate.timeout;
      cluster_config_ = candidate.cluster;
      timeout_ = candidate.timeout;
      min_points_ = static_cast<int64_t>(candidate.cluster.min_points);
      if (changed) {++roi_revision_;}
    }
    if (changed) {clear_detection_result();}
    publish();
    refresh_editor_markers();
    message = "Parameters and current ROI saved and applied: " + roi_config_file_;
    RCLCPP_INFO(get_logger(), "%s", message.c_str());
    return true;
  }

  void commit_roi(const RoiBounds & candidate)
  {
    {
      std::lock_guard<std::mutex> lock(roi_mutex_);
      min_x_ = candidate.min_x; max_x_ = candidate.max_x;
      min_y_ = candidate.min_y; max_y_ = candidate.max_y;
      min_z_ = candidate.min_z; max_z_ = candidate.max_z;
      ++roi_revision_;
    }
    // Clear the old result without changing input health. Paused detection stays paused.
    clear_detection_result();
    publish();
    refresh_editor_markers();
  }

  bool update_boundary(const std::string & name, double coordinate, std::string & error)
  {
    if (cargo_y_limited_ && (name == "roi_min_y" || name == "roi_max_y")) {
      error = "ROI 1 Y bounds are controlled by the loading task";
      return false;
    }
    if (dynamic_.enabled && (name=="roi_max_x" || (name=="roi_min_x" &&
      coordinate > std::min(dynamic_.config.lower, 1.52)-mid360_obstacle_avoidance::kMinRoiExtent))) {
      error="Boundary is controlled or limited by dynamic ROI; disable dynamic mode first"; return false;
    }
    auto settings = locked_settings();
    auto & candidate = settings.roi;
    if (!mid360_obstacle_avoidance::move_roi_boundary(candidate, name, coordinate, error)) {
      return false;
    }
    try {
      settings.validate();
    } catch (const std::exception & exception) {
      error = exception.what();
      return false;
    }
    commit_roi(candidate);
    error = "ROI updated in memory (not saved)";
    return true;
  }

  bool save_roi(std::string & message)
  {
    bool success = false;
    try {
      auto values = mid360_obstacle_avoidance::roi_yaml_values(locked_roi());
      add_extra_yaml(values);
      add_dynamic_yaml(values);
      success = mid360_obstacle_avoidance::save_numeric_to_yaml(
        roi_config_file_, values, message, get_fully_qualified_name());
    } catch (const std::exception & exception) {
      message = exception.what();
    }
    if (success) {
      message = "Saved ROI to " + roi_config_file_;
      RCLCPP_INFO(get_logger(), "%s", message.c_str());
    } else {
      RCLCPP_ERROR(get_logger(), "Failed to save ROI: %s", message.c_str());
    }
    return success;
  }

  bool reset_roi(std::string & message)
  {
    if (cargo_y_limited_) {
      message = "Wait until the loading task restores the ROI before resetting";
      return false;
    }
    if (dynamic_.enabled) {message="Disable dynamic ROI before resetting startup values"; return false;}
    auto candidate = locked_settings();
    candidate.roi = startup_roi_;
    try {
      candidate.validate();
      for (const auto & roi : startup_extra_rois_) {auto check = candidate; check.roi = roi; check.validate();}
    } catch (const std::exception & exception) {
      message = exception.what();
      return false;
    }
    {
      std::lock_guard<std::mutex> lock(roi_mutex_);
      extra_rois_ = startup_extra_rois_;
      extra_key_needed_ = extra_key_needed_ || !extra_rois_.empty();
    }
    commit_roi(startup_roi_);
    message = "Reloaded startup ROI values (not saved)";
    return true;
  }

  void save_menu_callback(const Feedback::ConstSharedPtr)
  {
    std::string message;
    save_roi(message);
  }

  void reload_menu_callback(const Feedback::ConstSharedPtr)
  {
    std::string message;
    if (reset_roi(message)) {
      RCLCPP_INFO(get_logger(), "%s", message.c_str());
    } else {
      RCLCPP_ERROR(get_logger(), "Cannot reload startup ROI: %s", message.c_str());
    }
  }

  void publish()
  {
    update_dynamic();
    const bool expired = cloud_timed_out();
    if (expired && (has_valid_cloud_ || detection_enabled_)) {
      invalidate();
    }
    if (dynamic_.enabled && dynamic_result_.fault && !status_.obstacle_detected) {
      status_.nearest_distance=std::numeric_limits<float>::quiet_NaN();
    }
    status_.stop_required = detection_enabled_ &&
      (status_.obstacle_detected || expired || dynamic_result_.fault ||
       (dynamic_pending_cloud_ && !roi_handoff_pending_));
    const double current=monotonic();
    const auto health_key=dynamic_result_.mode+dynamic_result_.reason;
    const bool new_frame=status_.header.stamp!=last_published_frame_;
    const bool ui_due=current-last_ui_publish_>=.1 || health_key!=last_health_key_;
    const bool fast_due=dynamic_.direct_pose() && (current-last_dynamic_publish_>=1.0/50.0 || health_key!=last_dynamic_health_);
    if (ui_due || fast_due) {
      last_dynamic_publish_=current; last_dynamic_health_=health_key;
      dynamic_pub_->publish(dynamic_message());
    }
    if (ui_due) {
      last_ui_publish_=current;last_health_key_=health_key;
    }
    if (new_frame || ui_due) {detection_snapshot_pub_->publish(detection_snapshot_);}
    if (ui_due && roi_state_pub_ && rois_pub_) {
      roi_state_pub_->publish(roi_message()); rois_pub_->publish(collection_message());
      roi_marker_pub_->publish(make_roi_marker(effective_rois().front()));
      if (published_config_revision_!=roi_revision_) {
        detector_config_pub_->publish(config_message());published_config_revision_=roi_revision_;
      }
    }
    const bool safety_changed=status_.stop_required!=last_published_stop_ || status_.data_valid!=last_published_valid_;
    if (!ui_due && !safety_changed && !new_frame) {return;}
    last_published_stop_=status_.stop_required;last_published_valid_=status_.data_valid;
    last_published_frame_=status_.header.stamp;
    status_pub_->publish(status_);
    std_msgs::msg::Bool stop;
    stop.data = status_.stop_required;
    stop_pub_->publish(stop);
    std_msgs::msg::Bool enabled;
    enabled.data = detection_enabled_;
    detection_enabled_pub_->publish(enabled);
  }

  mid360_obstacle_avoidance::SecondBoxMotion motion_;
  double last_ui_publish_=-1;
  double last_dynamic_publish_=-1;
  std::string last_dynamic_health_;
  std::string last_health_key_;
  std::string last_motion_fault_;
  uint64_t published_config_revision_=std::numeric_limits<uint64_t>::max();
  uint64_t applied_config_revision_=std::numeric_limits<uint64_t>::max();
  bool last_published_stop_=false,last_published_valid_=false;
  builtin_interfaces::msg::Time last_published_frame_;
  double motion_cloud_stamp_=0;
  double motion_cloud_received_wall_=0;
  double motion_cloud_span_=0;
  uint32_t motion_cloud_max_offset_=0;
  bool motion_cloud_clock_ok_=false;
  mid360_obstacle_avoidance::MotionQuery motion_result_;
  DetectionState detection_snapshot_;
  rclcpp::Publisher<DetectionState>::SharedPtr detection_snapshot_pub_;
  rclcpp::Subscription<mid360_obstacle_avoidance::msg::SecondBoxMotion>::SharedPtr motion_sub_;
  mid360_obstacle_avoidance::DynamicRoi dynamic_;
  mid360_obstacle_avoidance::DynamicResult dynamic_result_;
  bool dynamic_pending_cloud_=false, dynamic_yaml_needed_=false;
  bool roi_handoff_pending_=false;
  rclcpp::Publisher<DynamicState>::SharedPtr dynamic_pub_;
  rclcpp::Subscription<LoadingMessage>::SharedPtr context_sub_;
  rclcpp::Subscription<PoseMessage>::SharedPtr pose_sub_;
  rclcpp::Service<DynamicMode>::SharedPtr dynamic_service_;
  std::string input_topic_, expected_frame_, roi_config_file_;
  double min_x_, max_x_, min_y_, max_y_, min_z_, max_z_, timeout_;
  bool enable_roi_editor_, enable_web_editor_;
  bool detection_enabled_;
  std::vector<RoiBounds> extra_rois_, startup_extra_rois_;
  bool extra_key_needed_ = false;
  uint64_t roi_revision_ = 0;
  rclcpp::Publisher<RoiState>::SharedPtr roi_state_pub_;
  rclcpp::Publisher<RoiCollection>::SharedPtr rois_pub_;
  rclcpp::Publisher<DetectorConfig>::SharedPtr detector_config_pub_;
  rclcpp::Service<ApplyDetectorConfig>::SharedPtr apply_config_service_;
  bool cargo_y_limited_ = false;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr cargo_y_service_;
  rclcpp::Service<SetRoiBoundary>::SharedPtr set_roi_service_;
  rclcpp::Service<ManageRois>::SharedPtr manage_rois_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_roi_service_, reset_roi_service_;
  mid360_obstacle_avoidance::RoiBounds startup_roi_;
  mid360_obstacle_avoidance::ClusterConfig cluster_config_;
  int64_t min_points_;
  Status status_;
  Clock::time_point last_cloud_;
  Clock::time_point enabled_since_;
  bool has_valid_cloud_ = false;
  mutable std::mutex roi_mutex_;
  bool timing_enabled_{false};
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr timing_pub_;
  rclcpp::Publisher<Status>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr roi_diagnostics_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr stop_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr detection_enabled_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr detection_control_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr roi_marker_pub_;
  rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::shared_ptr<interactive_markers::InteractiveMarkerServer> interactive_server_;
  interactive_markers::MenuHandler menu_handler_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<Mid360ObstacleNode>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("mid360_obstacle_avoidance"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
