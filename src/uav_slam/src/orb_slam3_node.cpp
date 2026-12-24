// Stereo visual SLAM with ORB-SLAM3 for the simulated UAV.
//
// Subscribes to the stereo images and their calibration, and publishes:
//   /uav/slam/pose         geometry_msgs/PoseStamped   base_link in map, for every tracked image
//   /uav/slam/path         nav_msgs/Path               all keyframes, corrected after loop closures
//   /uav/slam/map_points   sensor_msgs/PointCloud2     all map points
//   /uav/slam/status       std_msgs/String             waiting, initializing, tracking, lost
//   TF map -> odom, and with publish_odom:=true also odom -> base_link
// Services (std_srvs/Trigger):
//   /uav/slam/save_map     writes the map to a new folder inside map_folder
//   /uav/slam/reset        starts again with an empty map
//
// Conventions: T_a_b is the pose of frame b in frame a.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <unistd.h>

#include <Eigen/Geometry>
#include <opencv2/core/persistence.hpp>
#include <opencv2/imgproc.hpp>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/synchronizer.h>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include "Atlas.h"
#include "KeyFrame.h"
#include "Map.h"
#include "MapPoint.h"
#include "System.h"
#include "Tracking.h"

using Eigen::Isometry3d;
using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::Image;

namespace
{

Isometry3d to_isometry(const Sophus::SE3f & t)
{
  Isometry3d result = Isometry3d::Identity();
  result.linear() = t.unit_quaternion().cast<double>().normalized().toRotationMatrix();
  result.translation() = t.translation().cast<double>();
  return result;
}

/// Remove the rounding errors that build up when many rotations are multiplied.
Isometry3d normalized(const Isometry3d & t)
{
  Isometry3d result = t;
  result.linear() = Eigen::Quaterniond(t.rotation()).normalized().toRotationMatrix();
  return result;
}

/// The image as 8 bit grey values. Without copying if it is mono8 already.
cv::Mat to_grey(const Image & image)
{
  const int channels = image.encoding == "mono8" ? 1 : 3;
  const cv::Mat raw(
    static_cast<int>(image.height), static_cast<int>(image.width), CV_8UC(channels),
    const_cast<unsigned char *>(image.data.data()), image.step);
  if (channels == 1) {
    return raw;
  }
  cv::Mat grey;
  cv::cvtColor(raw, grey, image.encoding == "bgr8" ? cv::COLOR_BGR2GRAY : cv::COLOR_RGB2GRAY);
  return grey;
}

}  // namespace

class OrbSlam3Node : public rclcpp::Node
{
public:
  OrbSlam3Node()
  : Node("orb_slam3"), buffer_(get_clock()), listener_(buffer_, this), broadcaster_(this)
  {
    vocabulary_ = declare_parameter<std::string>("vocabulary", "");
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    camera_frame_ = declare_parameter<std::string>("camera_frame", "left_camera_optical_frame");
    publish_odom_ = declare_parameter<bool>("publish_odom", false);
    features_ = declare_parameter<int>("features", 800);
    scale_factor_ = declare_parameter<double>("scale_factor", 1.2);
    levels_ = declare_parameter<int>("levels", 4);
    fast_threshold_ = declare_parameter<int>("fast_threshold", 20);
    fast_threshold_min_ = declare_parameter<int>("fast_threshold_min", 7);
    close_depth_ = declare_parameter<double>("close_depth_baselines", 40.0);
    camera_rate_ = declare_parameter<int>("camera_rate", 30);
    map_period_ = declare_parameter<double>("map_period", 1.0);
    map_folder_ = declare_parameter<std::string>("map_folder", "maps");
    load_map_ = declare_parameter<std::string>("load_map", "");

    if (!std::filesystem::is_regular_file(vocabulary_)) {
      throw std::runtime_error(
              "ORB vocabulary not found: '" + vocabulary_ + "'. Run: bash tools/setup_orb_slam3.sh");
    }
    if (!load_map_.empty()) {
      read_map_info();
    }

    pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/uav/slam/pose", 10);
    const auto latched = rclcpp::QoS(1).transient_local();
    path_pub_ = create_publisher<nav_msgs::msg::Path>("/uav/slam/path", latched);
    points_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/uav/slam/map_points", latched);
    status_pub_ = create_publisher<std_msgs::msg::String>("/uav/slam/status", latched);
    reset_service_ = create_service<std_srvs::srv::Trigger>(
      "/uav/slam/reset",
      [this](
        const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr response) {
        reset_requested_ = true;
        response->success = true;
        response->message = "the map will be cleared with the next image";
      });

    save_service_ = create_service<std_srvs::srv::Trigger>(
      "/uav/slam/save_map",
      [this](
        const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr response) {
        // The tracking thread saves, because the map must not change meanwhile.
        std::unique_lock<std::mutex> lock(mutex_);
        if (!slam_ready_) {
          response->success = false;
          response->message = "SLAM has not started yet";
          return;
        }
        save_result_.reset();
        save_requested_ = true;
        wake_.notify_all();
        saved_.wait(lock, [this] {return stop_ || save_result_;});
        response->success = save_result_ && save_result_->first;
        response->message = save_result_ ? save_result_->second : "interrupted";
      });

    const auto info_qos = rclcpp::SensorDataQoS();
    left_info_sub_ = create_subscription<CameraInfo>(
      "/uav/stereo/left/camera_info", info_qos,
      [this](const CameraInfo::ConstSharedPtr message) {set_info(left_info_, message);});
    right_info_sub_ = create_subscription<CameraInfo>(
      "/uav/stereo/right/camera_info", info_qos,
      [this](const CameraInfo::ConstSharedPtr message) {set_info(right_info_, message);});
    const auto image_qos = rclcpp::SensorDataQoS().keep_last(10).get_rmw_qos_profile();
    left_sub_.subscribe(this, "/uav/stereo/left/image_raw", image_qos);
    right_sub_.subscribe(this, "/uav/stereo/right/image_raw", image_qos);
    sync_ = std::make_unique<Synchronizer>(Policy(10), left_sub_, right_sub_);
    sync_->registerCallback(&OrbSlam3Node::on_images, this);

    set_status("waiting");
    worker_ = std::thread(
      [this] {
        try {
          work();
        } catch (const std::exception & error) {
          RCLCPP_FATAL(get_logger(), "%s", error.what());
          failed_ = true;
          rclcpp::shutdown();
        }
      });
  }

  ~OrbSlam3Node() override
  {
    stop_ = true;
    wake_.notify_all();
    if (worker_.joinable()) {
      worker_.join();
    }
    if (slam_) {
      slam_->Shutdown();
    }
  }

  bool failed() const {return failed_;}

private:
  using Policy = message_filters::sync_policies::ExactTime<Image, Image>;
  using Synchronizer = message_filters::Synchronizer<Policy>;
  /// Identifies one ORB-SLAM3 map: the number of its first keyframe. The number of
  /// the map itself does not work, because a map gets another one in a merge.
  using MapKey = unsigned long;

  // --- Receiving -----------------------------------------------------------

  void set_info(CameraInfo::ConstSharedPtr & target, const CameraInfo::ConstSharedPtr & message)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    target = message;
    if (left_info_ && right_info_) {
      left_info_sub_.reset();
      right_info_sub_.reset();
      wake_.notify_all();
    }
  }

  void on_images(const Image::ConstSharedPtr & left, const Image::ConstSharedPtr & right)
  {
    // Keep only the newest pair. If tracking falls behind it skips images
    // instead of working on old ones.
    std::lock_guard<std::mutex> lock(mutex_);
    if (left_ && slam_ready_) {
      ++skipped_;
    }
    left_ = left;
    right_ = right;
    wake_.notify_all();
  }

  // --- Tracking, in its own thread ------------------------------------------

  void work()
  {
    {
      std::unique_lock<std::mutex> lock(mutex_);
      wake_.wait(lock, [this] {return stop_ || (left_info_ && right_info_);});
    }
    if (stop_) {
      return;
    }
    start_slam();
    while (true) {
      Image::ConstSharedPtr left, right;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        wake_.wait(lock, [this] {return stop_ || left_ || save_requested_;});
        if (stop_) {
          return;
        }
        if (!save_requested_) {
          left = std::exchange(left_, nullptr);
          right = std::exchange(right_, nullptr);
        }
      }
      if (left) {
        track(*left, *right);
      } else {
        const auto result = save_map();
        std::lock_guard<std::mutex> lock(mutex_);
        save_requested_ = false;
        save_result_ = result;
        saved_.notify_all();
      }
    }
  }

  void start_slam()
  {
    const std::string settings = write_settings();
    RCLCPP_INFO(get_logger(), "Loading the ORB vocabulary; this takes some seconds");
    slam_ = std::make_unique<ORB_SLAM3::System>(
      vocabulary_, settings, ORB_SLAM3::System::STEREO, false);
    std::filesystem::remove(settings);
    std::lock_guard<std::mutex> lock(mutex_);
    slam_ready_ = true;
    RCLCPP_INFO(get_logger(), "ORB-SLAM3 is ready");
  }

  /// Write ORB-SLAM3's settings file from the calibration and our parameters.
  std::string write_settings()
  {
    const auto & p = left_info_->p;
    const double baseline = -right_info_->p[3] / right_info_->p[0];
    if (!(p[0] > 0) || !(baseline > 0)) {
      throw std::runtime_error("camera_info holds no valid stereo calibration");
    }
    RCLCPP_INFO(
      get_logger(), "Camera: %ux%u, fx %.1f, baseline %.3f m",
      left_info_->width, left_info_->height, p[0], baseline);

    const auto path = std::filesystem::temp_directory_path() /
      ("orb_slam3_settings_" + std::to_string(getpid()) + ".yaml");
    std::ofstream file(path);
    // ORB-SLAM3 insists on a decimal point in every real number.
    file << std::fixed << std::setprecision(6)
         << "%YAML:1.0\n"
         << "File.version: \"1.0\"\n"
         << "Camera.type: \"Rectified\"\n"
         << "Camera1.fx: " << p[0] << "\nCamera1.fy: " << p[5] << "\n"
         << "Camera1.cx: " << p[2] << "\nCamera1.cy: " << p[6] << "\n"
         << "Stereo.b: " << baseline << "\nStereo.ThDepth: " << close_depth_ << "\n"
         << "Camera.width: " << left_info_->width << "\nCamera.height: " << left_info_->height << "\n"
         << "Camera.fps: " << camera_rate_ << "\nCamera.RGB: 1\n"
         << "ORBextractor.nFeatures: " << features_ << "\n"
         << "ORBextractor.scaleFactor: " << scale_factor_ << "\n"
         << "ORBextractor.nLevels: " << levels_ << "\n"
         << "ORBextractor.iniThFAST: " << fast_threshold_ << "\n"
         << "ORBextractor.minThFAST: " << fast_threshold_min_ << "\n";
    if (!load_map_.empty()) {
      file << "System.LoadAtlasFromFile: \"" << (std::filesystem::path(load_map_) / MAP_FILE).string() << "\"\n";
    }
    // Required by ORB-SLAM3, although its viewer is not used.
    for (const char * name : {"KeyFrameSize", "KeyFrameLineWidth", "GraphLineWidth", "PointSize",
        "CameraSize", "CameraLineWidth", "ViewpointX", "ViewpointY", "ViewpointZ", "ViewpointF",
        "imageViewScale"})
    {
      file << "Viewer." << name << ": 1.0\n";
    }
    if (!file.flush()) {
      throw std::runtime_error("cannot write " + path.string());
    }
    return path;
  }

  void track(const Image & left, const Image & right)
  {
    if (!T_base_cam_ && !find_camera()) {
      return;
    }
    if (reset_requested_.exchange(false)) {
      slam_->Reset();
      T_map_world_.clear();
      T_map_base_.reset();
      T_odom_base_.reset();
      last_step_ = Isometry3d::Identity();
      last_key_.reset();
      RCLCPP_INFO(get_logger(), "Map cleared");
    }

    const auto start = std::chrono::steady_clock::now();
    const rclcpp::Time stamp(left.header.stamp, get_clock()->get_clock_type());
    const auto map_before = current_map();
    const Isometry3d T_cam_world = to_isometry(
      slam_->TrackStereo(to_grey(left), to_grey(right), stamp.seconds()));
    const auto map_after = current_map();
    count_time(std::chrono::steady_clock::now() - start);

    const int state = slam_->GetTrackingState();
    const bool tracking = state == ORB_SLAM3::Tracking::OK;
    set_status(
      tracking ? "tracking" :
      state == ORB_SLAM3::Tracking::RECENTLY_LOST || state == ORB_SLAM3::Tracking::LOST ? "lost" :
      "initializing");

    // While the current map is being replaced, it is unknown which map the pose
    // belongs to. The next image is clear again.
    if (tracking && map_after && (map_before == map_after || !map_before)) {
      publish_pose(T_cam_world.inverse() * T_base_cam_->inverse(), *map_after, stamp);
    }
    if (std::abs((stamp - last_map_time_).seconds()) >= map_period_) {
      last_map_time_ = stamp;
      publish_map(stamp);
    }
  }

  bool find_camera()
  {
    try {
      T_base_cam_ = tf2::transformToEigen(
        buffer_.lookupTransform(base_frame_, camera_frame_, tf2::TimePointZero));
      return true;
    } catch (const tf2::TransformException & error) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Waiting for the camera's transform: %s", error.what());
      return false;
    }
  }

  std::optional<MapKey> current_map()
  {
    return key_of(slam_->GetAtlas()->GetCurrentMap());
  }

  static std::optional<MapKey> key_of(ORB_SLAM3::Map * map)
  {
    if (!map || map->KeyFramesInMap() == 0 || !map->GetOriginKF()) {
      return std::nullopt;
    }
    return map->GetOriginKF()->mnId;
  }

  // --- Publishing ------------------------------------------------------------

  /// T_world_base is the UAV in the coordinates of an ORB-SLAM3 map, which start
  /// at the camera pose where that map was begun.
  void publish_pose(const Isometry3d & T_world_base, const MapKey & key, const rclcpp::Time & stamp)
  {
    std::optional<Isometry3d> T_odom_base;
    if (!publish_odom_) {
      T_odom_base = find_odom(stamp);
      if (!T_odom_base && !T_map_base_) {
        return;                      // the first pose needs odom, to place the map
      }
    }
    if (!T_map_world_.count(key)) {
      place_map(key, T_world_base, T_odom_base.value_or(Isometry3d::Identity()));
    } else if (last_key_ && key != *last_key_) {
      RCLCPP_INFO(get_logger(), "Known place recognised: joined with the earlier map");
    }

    const Isometry3d T_map_base = normalized(T_map_world_.at(key) * T_world_base);
    if (publish_odom_) {
      T_odom_base = advance_odom(T_map_base, key != last_key_);
    }
    T_map_base_ = T_map_base;
    last_key_ = key;

    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = stamp;
    pose.header.frame_id = map_frame_;
    pose.pose = tf2::toMsg(T_map_base);
    pose_pub_->publish(pose);

    if (T_odom_base) {
      std::vector<geometry_msgs::msg::TransformStamped> transforms{
        transform(T_map_base * T_odom_base->inverse(), map_frame_, odom_frame_, stamp)};
      if (publish_odom_) {
        transforms.push_back(transform(*T_odom_base, odom_frame_, base_frame_, stamp));
      }
      broadcaster_.sendTransform(transforms);
    }
  }

  /// Decide where a new ORB-SLAM3 map lies in the map frame.
  void place_map(const MapKey & key, const Isometry3d & T_world_base, const Isometry3d & T_odom_base)
  {
    // The first map makes map and odom coincide. A later one starts where the
    // UAV was last seen; if ORB-SLAM3 recognises a known place, it merges the
    // two maps and the pose is correct again.
    const Isometry3d T_map_base = T_map_base_.value_or(T_odom_base);
    T_map_world_[key] = T_map_base * T_world_base.inverse();
    if (T_map_base_) {
      RCLCPP_WARN(
        get_logger(), "Tracking was lost: started a new map at the last known position. "
        "The pose is off by the distance flown since then, until a known place is recognised.");
    } else {
      RCLCPP_INFO(
        get_logger(), load_map_.empty() ? "Map started" :
        "Looking for a known place of the loaded map. Until then the pose starts at odom.");
    }
  }

  std::optional<Isometry3d> find_odom(const rclcpp::Time & stamp)
  {
    try {
      return tf2::transformToEigen(
        buffer_.lookupTransform(
          odom_frame_, base_frame_, stamp, rclcpp::Duration::from_seconds(0.1)));
    } catch (const tf2::TransformException & error) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "No %s -> %s, so map -> odom is not published: %s",
        odom_frame_.c_str(), base_frame_.c_str(), error.what());
      return std::nullopt;
    }
  }

  /// Visual odometry: the sum of all steps, without the jumps that corrections of
  /// the map cause. Those end up in map -> odom, as ROS expects.
  Isometry3d advance_odom(const Isometry3d & T_map_base, bool other_map)
  {
    const bool corrected = slam_->MapChanged() || other_map;
    if (!T_odom_base_ || !T_map_base_) {
      T_odom_base_ = Isometry3d::Identity();
    } else {
      if (!corrected) {
        last_step_ = T_map_base_->inverse() * T_map_base;
      }
      T_odom_base_ = normalized(*T_odom_base_ * last_step_);
    }
    return *T_odom_base_;
  }

  static geometry_msgs::msg::TransformStamped transform(
    const Isometry3d & t, const std::string & parent, const std::string & child,
    const rclcpp::Time & stamp)
  {
    auto message = tf2::eigenToTransform(t);
    message.header.stamp = stamp;
    message.header.frame_id = parent;
    message.child_frame_id = child;
    return message;
  }

  struct MapContent
  {
    std::vector<Eigen::Vector3f> points;
    std::map<double, Isometry3d> keyframes;                 // UAV poses by time
  };

  /// All points and keyframes, in the map frame.
  MapContent collect_map()
  {
    MapContent content;
    auto & [points, keyframes] = content;
    for (ORB_SLAM3::Map * map : slam_->GetAtlas()->GetAllMaps()) {
      const auto key = key_of(map);
      if (!key || !T_map_world_.count(*key)) {
        continue;
      }
      const Isometry3d & T_map_world = T_map_world_.at(*key);
      const Eigen::Isometry3f T = T_map_world.cast<float>();
      for (ORB_SLAM3::MapPoint * point : map->GetAllMapPoints()) {
        if (point && !point->isBad()) {
          points.push_back(T * point->GetWorldPos());
        }
      }
      for (ORB_SLAM3::KeyFrame * keyframe : map->GetAllKeyFrames()) {
        if (keyframe && !keyframe->isBad()) {
          keyframes[keyframe->mTimeStamp] =
            T_map_world * to_isometry(keyframe->GetPoseInverse()) * T_base_cam_->inverse();
        }
      }
    }
    return content;
  }

  // --- Map files --------------------------------------------------------------

  std::pair<bool, std::string> save_map()
  {
    try {
      if (!T_base_cam_ || collect_map().keyframes.empty()) {
        return {false, "there is no map yet"};
      }
      const std::time_t now = std::time(nullptr);
      std::ostringstream name;
      name << "map_" << std::put_time(std::localtime(&now), "%Y-%m-%d_%H-%M-%S");
      const auto folder = std::filesystem::absolute(map_folder_) / name.str();
      std::filesystem::create_directories(folder);

      if (!slam_->SaveMaps(folder / MAP_FILE)) {
        return {false, "cannot write to " + folder.string()};
      }
      // Only now, because ORB-SLAM3 first finished any correction that was still running.
      const MapContent content = collect_map();
      write_map_info(folder / INFO_FILE);
      write_points(folder / "points.pcd", content.points);
      write_trajectory(folder / "trajectory.tum", content.keyframes);
      const std::string message = "saved " + std::to_string(content.points.size()) + " points and " +
        std::to_string(content.keyframes.size()) + " keyframes in " + folder.string();
      RCLCPP_INFO(get_logger(), "Map: %s", message.c_str());
      return {true, message};
    } catch (const std::exception & error) {
      RCLCPP_ERROR(get_logger(), "Map not saved: %s", error.what());
      return {false, error.what()};
    }
  }

  /// Where each ORB-SLAM3 map lies in the map frame, which ORB-SLAM3's file does not hold.
  void write_map_info(const std::string & file)
  {
    cv::FileStorage out(file, cv::FileStorage::WRITE);
    out << "maps" << "[";
    for (ORB_SLAM3::Map * map : slam_->GetAtlas()->GetAllMaps()) {
      const auto key = key_of(map);
      if (!key || !T_map_world_.count(*key)) {
        continue;
      }
      const Isometry3d & T = T_map_world_.at(*key);
      const Eigen::Quaterniond q(T.rotation());
      out << "{" << "first_keyframe" << static_cast<int>(*key)
          << "position" << "[" << T.translation().x() << T.translation().y() << T.translation().z() << "]"
          << "orientation_xyzw" << "[" << q.x() << q.y() << q.z() << q.w() << "]" << "}";
    }
    out << "]";
    out.release();
    if (!std::filesystem::exists(file)) {
      throw std::runtime_error("cannot write " + file);
    }
  }

  void read_map_info()
  {
    const auto folder = std::filesystem::absolute(load_map_);
    load_map_ = folder;
    cv::FileStorage in;
    if (!std::filesystem::is_regular_file(folder / MAP_FILE) ||
      !std::filesystem::is_regular_file(folder / INFO_FILE) ||
      !in.open(folder / INFO_FILE, cv::FileStorage::READ))
    {
      throw std::runtime_error("no saved map in " + folder.string());
    }
    for (const cv::FileNode & node : in["maps"]) {
      const cv::FileNode p = node["position"], q = node["orientation_xyzw"];
      Isometry3d T = Isometry3d::Identity();
      T.translation() << static_cast<double>(p[0]), static_cast<double>(p[1]), static_cast<double>(p[2]);
      T.linear() = Eigen::Quaterniond(
        static_cast<double>(q[3]), static_cast<double>(q[0]), static_cast<double>(q[1]),
        static_cast<double>(q[2])).normalized().toRotationMatrix();
      T_map_world_[static_cast<int>(node["first_keyframe"])] = T;
    }
    RCLCPP_INFO(get_logger(), "Continuing with the map in %s", folder.c_str());
  }

  static void write_points(const std::string & name, const std::vector<Eigen::Vector3f> & points)
  {
    std::ofstream file(name);
    file << "# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\n"
         << "FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
         << "WIDTH " << points.size() << "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
         << "POINTS " << points.size() << "\nDATA ascii\n" << std::fixed << std::setprecision(4);
    for (const auto & p : points) {
      file << p.x() << ' ' << p.y() << ' ' << p.z() << '\n';
    }
    if (!file.flush()) {
      throw std::runtime_error("cannot write " + name);
    }
  }

  static void write_trajectory(const std::string & name, const std::map<double, Isometry3d> & poses)
  {
    std::ofstream file(name);
    file << "# time x y z qx qy qz qw\n" << std::fixed << std::setprecision(6);
    for (const auto & [time, T] : poses) {
      const Eigen::Vector3d p = T.translation();
      const Eigen::Quaterniond q(T.rotation());
      file << time << ' ' << p.x() << ' ' << p.y() << ' ' << p.z() << ' '
           << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w() << '\n';
    }
    if (!file.flush()) {
      throw std::runtime_error("cannot write " + name);
    }
  }

  void publish_map(const rclcpp::Time & stamp)
  {
    const auto [points, keyframes] = collect_map();

    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.stamp = stamp;
    cloud.header.frame_id = map_frame_;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(points.size());
    sensor_msgs::PointCloud2Iterator<float> out(cloud, "x");
    for (const auto & point : points) {
      out[0] = point.x();
      out[1] = point.y();
      out[2] = point.z();
      ++out;
    }
    points_pub_->publish(cloud);

    nav_msgs::msg::Path path;
    path.header = cloud.header;
    for (const auto & [time, T_map_base] : keyframes) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header.stamp = rclcpp::Time(static_cast<int64_t>(time * 1e9));
      pose.header.frame_id = map_frame_;
      pose.pose = tf2::toMsg(T_map_base);
      path.poses.push_back(pose);
    }
    path_pub_->publish(path);
  }

  void set_status(const std::string & status)
  {
    if (status == status_) {
      return;
    }
    if (status == "lost") {
      RCLCPP_WARN(get_logger(), "Tracking lost");
    } else {
      RCLCPP_INFO(get_logger(), "Status: %s", status.c_str());
    }
    status_ = status;
    std_msgs::msg::String message;
    message.data = status;
    status_pub_->publish(message);
  }

  /// Report every 600 images how fast tracking is.
  void count_time(std::chrono::steady_clock::duration duration)
  {
    busy_ += std::chrono::duration<double>(duration).count();
    if (++images_ % 600) {
      return;
    }
    unsigned skipped;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      skipped = std::exchange(skipped_, 0);
    }
    RCLCPP_INFO(
      get_logger(), "%.0f ms per image; %u images skipped out of %u; %lu keyframes, %lu points",
      busy_ / 600 * 1e3, skipped, 600 + skipped,
      slam_->GetAtlas()->KeyFramesInMap(), slam_->GetAtlas()->MapPointsInMap());
    busy_ = 0;
  }

  static constexpr const char * MAP_FILE = "map.osa";          // written and read by ORB-SLAM3
  static constexpr const char * INFO_FILE = "map_info.yaml";

  // Parameters
  std::string map_folder_, load_map_;
  std::string vocabulary_, map_frame_, odom_frame_, base_frame_, camera_frame_;
  bool publish_odom_;
  int features_, levels_, fast_threshold_, fast_threshold_min_, camera_rate_;
  double scale_factor_, close_depth_, map_period_;

  // ROS
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  tf2_ros::TransformBroadcaster broadcaster_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr points_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_service_, save_service_;
  rclcpp::Subscription<CameraInfo>::SharedPtr left_info_sub_, right_info_sub_;
  message_filters::Subscriber<Image> left_sub_, right_sub_;
  std::unique_ptr<Synchronizer> sync_;

  // Shared between the ROS callbacks and the tracking thread
  std::mutex mutex_;
  std::condition_variable wake_, saved_;
  bool save_requested_ = false;
  std::optional<std::pair<bool, std::string>> save_result_;    // success, message
  CameraInfo::ConstSharedPtr left_info_, right_info_;
  Image::ConstSharedPtr left_, right_;
  bool slam_ready_ = false;
  unsigned skipped_ = 0;
  std::atomic<bool> stop_{false}, failed_{false}, reset_requested_{false};

  // Used only by the tracking thread
  std::unique_ptr<ORB_SLAM3::System> slam_;
  std::optional<Isometry3d> T_base_cam_;
  std::map<MapKey, Isometry3d> T_map_world_;    // where each ORB-SLAM3 map lies
  std::optional<Isometry3d> T_map_base_;        // last known pose
  std::optional<MapKey> last_key_;              // the map of that pose
  std::optional<Isometry3d> T_odom_base_;       // only with publish_odom
  Isometry3d last_step_ = Isometry3d::Identity();
  rclcpp::Time last_map_time_{0, 0, RCL_ROS_TIME};
  std::string status_;
  unsigned images_ = 0;
  double busy_ = 0;

  std::thread worker_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    auto node = std::make_shared<OrbSlam3Node>();
    rclcpp::spin(node);
    result = node->failed() ? 1 : 0;
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("orb_slam3"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  // ORB-SLAM3 never joins its own threads, and a normal exit would destroy
  // objects that they may still be using.
  std::fflush(nullptr);
  std::_Exit(result);
}
