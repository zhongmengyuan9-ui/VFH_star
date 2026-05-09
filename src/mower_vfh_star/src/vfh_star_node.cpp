#include <algorithm>
#include <chrono>
#include <sstream>
#include <iomanip>
#include <fstream>
#include <filesystem>
#include <ctime>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include <ctime>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

// 命名空间：将 VFH* 控制器相关实现封装起来，避免与其他包中的符号冲突。
namespace mower_vfh_star
{

// VfhStarNode：ROS2 节点类，负责订阅传感器/目标、执行 VFH* 避障规划并发布速度指令。
class VfhStarNode : public rclcpp::Node
{
public:
  // 构造函数：声明参数、创建订阅/发布器、启动控制定时器并初始化日志。
  VfhStarNode()
  : Node("vfh_star_node")
  {
    scan_topic_ = declare_parameter<std::string>("scan_topic", "/scan");  // scan_topic：激光雷达 LaserScan 订阅话题名
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/odom");  // odom_topic：里程计 Odometry 订阅话题名
    goal_topic_ = declare_parameter<std::string>("goal_topic", "/goal_pose");  // goal_topic：目标位姿 PoseStamped 订阅话题名
    cmd_vel_topic_ = declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");  // cmd_vel_topic：速度指令 Twist 发布话题名
    marker_topic_ = declare_parameter<std::string>("marker_topic", "/vfh_star/markers");  // marker_topic：RViz 可视化 MarkerArray 发布话题名
    planned_path_topic_ = declare_parameter<std::string>("planned_path_topic", "/vfh_star/planned_path");  // planned_path_topic：VFH* 前向预测路径 Path 发布话题名
    enable_csv_log_ = declare_parameter<bool>("enable_csv_log", true);  // enable_csv_log：是否启用 CSV 运动日志记录
    log_directory_ = declare_parameter<std::string>("log_directory", "/home/q/CSV文件");  // log_directory：CSV 日志文件保存目录
    robot_radius_ = declare_parameter<double>("robot_radius", 0.34);  // robot_radius：机器人本体半径，单位为米
    safety_margin_ = declare_parameter<double>("safety_margin", 0.06);  // safety_margin：障碍物避让安全裕量，单位为米
    laser_x_offset_ = declare_parameter<double>("laser_x_offset", 0.12);  // laser_x_offset：激光雷达相对 base_link 的 x 方向安装偏移，单位为米
    laser_y_offset_ = declare_parameter<double>("laser_y_offset", 0.0);  // laser_y_offset：激光雷达相对 base_link 的 y 方向安装偏移，单位为米
    sector_count_ = declare_parameter<int>("sector_count", 72);  // sector_count：极坐标直方图扇区数量
    histogram_threshold_ = declare_parameter<double>("histogram_threshold", 0.42);  // histogram_threshold：判断扇区是否被障碍物占用的直方图阈值
    histogram_low_threshold_ = declare_parameter<double>(
      "histogram_low_threshold",
      std::max(0.05, histogram_threshold_ - 0.06));  // histogram_low_threshold：扇区由占用恢复为空闲的低阈值
    histogram_high_threshold_ = declare_parameter<double>(
      "histogram_high_threshold",
      histogram_threshold_ + 0.06);  // histogram_high_threshold：扇区由空闲切换为占用的高阈值
    min_valley_width_ = declare_parameter<int>("min_valley_width", 2);  // min_valley_width：可通行谷区需要满足的最小连续扇区宽度
    influence_distance_ = declare_parameter<double>("influence_distance", 3.0);  // influence_distance：障碍物对直方图产生影响的最大距离，单位为米
    laser_min_range_ = declare_parameter<double>("laser_min_range", 0.20);  // laser_min_range：参与避障计算的最小激光有效距离，单位为米
    max_candidates_per_level_ = declare_parameter<int>("max_candidates_per_level", 12);  // max_candidates_per_level：每层前向搜索最多保留的候选方向数量
    lookahead_depth_ = declare_parameter<int>("lookahead_depth", 3);  // lookahead_depth：VFH* 前向搜索深度
    lookahead_step_distance_ = declare_parameter<double>("lookahead_step_distance", 0.40);  // lookahead_step_distance：前向搜索每一步的模拟移动距离，单位为米
    lookahead_discount_ = declare_parameter<double>("lookahead_discount", 0.75);  // lookahead_discount：多步前向代价的折扣系数
    max_forward_candidate_angle_ = declare_parameter<double>("max_forward_candidate_angle", 1.35);  // max_forward_candidate_angle：候选方向允许的最大前向偏转角，单位为弧度
    min_progress_step_ = declare_parameter<double>("min_progress_step", 0.02);  // min_progress_step：每一步期望产生的最小目标进展距离，单位为米
    // trajectory_check_distance 是 VFH* 前向仿真使用的硬碰撞检查距离。
    // 它应大于 lookahead_step_distance，使机器人在障碍物进入停止区之前就开始转向。
    trajectory_check_distance_ = declare_parameter<double>("trajectory_check_distance", 1.60);  // trajectory_check_distance：前向轨迹硬碰撞检查距离，单位为米
    critical_clearance_margin_ = declare_parameter<double>("critical_clearance_margin", 0.04);  // critical_clearance_margin：硬碰撞安全距离的额外裕量，单位为米
    progress_soft_penalty_ = declare_parameter<double>("progress_soft_penalty", 3.0);  // progress_soft_penalty：进展不足时的软惩罚权重
    histogram_distance_power_ = declare_parameter<double>("histogram_distance_power", 0.75);  // histogram_distance_power：障碍物距离对直方图强度影响的幂指数
    weight_target_ = declare_parameter<double>("weight_target", 5.0);  // weight_target：朝向目标方向代价权重
    weight_smooth_ = declare_parameter<double>("weight_smooth", 2.0);  // weight_smooth：转向平滑性代价权重
    weight_obstacle_ = declare_parameter<double>("weight_obstacle", 1.1);  // weight_obstacle：局部障碍物距离代价权重
    weight_path_obstacle_ = declare_parameter<double>("weight_path_obstacle", 2.4);  // weight_path_obstacle：前向轨迹障碍物距离代价权重
    weight_reverse_ = declare_parameter<double>("weight_reverse", 4.0);  // weight_reverse：背离目标或倒退趋势的代价权重
    weight_turn_ = declare_parameter<double>("weight_turn", 0.5);  // weight_turn：转角大小代价权重
    weight_progress_ = declare_parameter<double>("weight_progress", 2.2);  // weight_progress：朝目标前进收益权重
    control_frequency_ = declare_parameter<double>("control_frequency", 20.0);  // control_frequency：控制循环频率，单位为 Hz
    max_linear_velocity_ = declare_parameter<double>("max_linear_velocity", 0.35);  // max_linear_velocity：最大线速度，单位为米每秒
    min_linear_velocity_ = declare_parameter<double>("min_linear_velocity", 0.04);  // min_linear_velocity：非零前进时允许的最小线速度，单位为米每秒
    max_angular_velocity_ = declare_parameter<double>("max_angular_velocity", 1.20);  // max_angular_velocity：最大角速度，单位为弧度每秒
    angular_gain_ = declare_parameter<double>("angular_gain", 1.80);  // angular_gain：正常避障转向角速度比例增益
    goal_align_angular_gain_ = declare_parameter<double>("goal_align_angular_gain", 1.20);  // goal_align_angular_gain：到达目标点后对齐目标朝向的角速度比例增益
    heading_slowdown_angle_ = declare_parameter<double>("heading_slowdown_angle", 0.90);  // heading_slowdown_angle：航向误差超过该角度后开始明显降速，单位为弧度
    goal_tolerance_ = declare_parameter<double>("goal_tolerance", 0.20);  // goal_tolerance：目标位置到达容差，单位为米
    goal_angle_tolerance_ = declare_parameter<double>("goal_angle_tolerance", 0.12);  // goal_angle_tolerance：目标朝向到达容差，单位为弧度
    slow_down_distance_ = declare_parameter<double>("slow_down_distance", 1.00);  // slow_down_distance：接近目标时开始减速的距离，单位为米
    avoidance_distance_ = declare_parameter<double>("avoidance_distance", 1.05);  // avoidance_distance：避障规划使用的前向参考距离，单位为米
    avoidance_clearance_ = declare_parameter<double>("avoidance_clearance", 0.65);  // avoidance_clearance：期望避障净空距离，单位为米
    front_slow_distance_ = declare_parameter<double>("front_slow_distance", 0.95);  // front_slow_distance：前方障碍触发减速的距离，单位为米
    stop_distance_ = declare_parameter<double>("stop_distance", 0.38);  // stop_distance：前方障碍触发停止的距离，单位为米
    front_stop_angle_ = declare_parameter<double>("front_stop_angle", 0.45);  // front_stop_angle：前方停止检测半角，单位为弧度
    front_avoidance_angle_ = declare_parameter<double>("front_avoidance_angle", 0.55);  // front_avoidance_angle：前方减速/避障检测半角，单位为弧度
    escape_angular_velocity_ = declare_parameter<double>("escape_angular_velocity", 0.45);  // escape_angular_velocity：找不到安全谷区时原地脱困旋转角速度，单位为弧度每秒
    // heading_deadband 用于抑制目标角度的左右微小变化，避免形成抖动转向命令。
    // selected_angle_filter_gain 在世界坐标一致的方向上平滑选中的运动方向。
    // angular_velocity_filter_gain 用于平滑最终发布的 cmd_vel.angular.z。
    // linear_velocity_filter_gain 用于平滑加速度，但不会延迟紧急停车。
    // direction_switch_penalty 用于抑制频繁切换到差异很大的谷区，除非新方向明显更优。
    heading_deadband_ = declare_parameter<double>("heading_deadband", 0.05);  // heading_deadband：小航向误差死区，防止左右微小抖动，单位为弧度
    selected_angle_filter_gain_ = declare_parameter<double>("selected_angle_filter_gain", 0.35);  // selected_angle_filter_gain：选中方向滤波增益
    angular_velocity_filter_gain_ = declare_parameter<double>("angular_velocity_filter_gain", 0.45);  // angular_velocity_filter_gain：最终角速度命令滤波增益
    linear_velocity_filter_gain_ = declare_parameter<double>("linear_velocity_filter_gain", 0.45);  // linear_velocity_filter_gain：线速度命令滤波增益
    direction_switch_penalty_ = declare_parameter<double>("direction_switch_penalty", 1.0);  // direction_switch_penalty：方向频繁切换惩罚系数
    publish_markers_ = declare_parameter<bool>("publish_markers", true);  // publish_markers：是否发布 RViz 可视化标记
    if (sector_count_ < 18) {
      RCLCPP_WARN(get_logger(), "sector_count is too small; forcing it to 18.");
      sector_count_ = 18;
    }
    if (min_valley_width_ < 1) {
      min_valley_width_ = 1;
    }
    if (max_candidates_per_level_ < 1) {
      max_candidates_per_level_ = 1;
    }
    trajectory_check_distance_ = std::max(trajectory_check_distance_, lookahead_step_distance_);
    histogram_distance_power_ = clampValue(histogram_distance_power_, 0.35, 2.0);
    histogram_low_threshold_ = std::max(0.0, histogram_low_threshold_);
    histogram_high_threshold_ = std::max(histogram_low_threshold_, histogram_high_threshold_);
    histogram_threshold_ = 0.5 * (histogram_low_threshold_ + histogram_high_threshold_);
    selected_angle_filter_gain_ = clampValue(selected_angle_filter_gain_, 0.0, 1.0);
    angular_velocity_filter_gain_ = clampValue(angular_velocity_filter_gain_, 0.0, 1.0);
    linear_velocity_filter_gain_ = clampValue(linear_velocity_filter_gain_, 0.0, 1.0);
    sector_width_ = 2.0 * kPi / static_cast<double>(sector_count_);

    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic_,
      rclcpp::SensorDataQoS(),
      std::bind(&VfhStarNode::scanCallback, this, std::placeholders::_1));

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_,
      rclcpp::QoS(20),
      std::bind(&VfhStarNode::odomCallback, this, std::placeholders::_1));

    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      goal_topic_,
      rclcpp::QoS(10),
      std::bind(&VfhStarNode::goalCallback, this, std::placeholders::_1));

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic_, 10);
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(marker_topic_, 10);
    planned_path_pub_ = create_publisher<nav_msgs::msg::Path>(planned_path_topic_, 10);

    auto period = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::duration<double>(1.0 / std::max(1.0, control_frequency_)));
    timer_ = create_wall_timer(period, std::bind(&VfhStarNode::controlLoop, this));

    initLog();

    RCLCPP_INFO(
      get_logger(),
      "VFH* controller started. scan=%s odom=%s goal=%s cmd_vel=%s",
      scan_topic_.c_str(),
      odom_topic_.c_str(),
      goal_topic_.c_str(),
      cmd_vel_topic_.c_str());
  }

  // 析构函数：节点退出时刷新并关闭 CSV 日志文件。
  ~VfhStarNode() override
  {
    if (log_file_.is_open()) {
      log_file_.flush();
      log_file_.close();
    }
  }

private:
  // ObstaclePoint：机器人局部坐标系下的二维障碍点。
  struct ObstaclePoint
  {
    double x;
    double y;
  };

  // Interval：极坐标直方图中的连续空闲扇区区间，支持跨越数组边界。
  struct Interval
  {
    int start;
    int end;
  };

  // 常量：圆周率，用于角度归一化和扇区计算。
  static constexpr double kPi = 3.1415926535897932384626433832795;
  // 常量：大数，表示无穷大代价或不可行路径。
  static constexpr double kInf = 1.0e9;

  // 将数值限制在 [low, high] 范围内，防止参数或控制量越界。
  static double clampValue(double value, double low, double high)
  {
    return std::min(std::max(value, low), high);
  }

  // 将角度归一化到 (-pi, pi] 范围内，便于比较和控制。
  static double normalizeAngle(double angle)
  {
    while (angle > kPi) {
      angle -= 2.0 * kPi;
    }
    while (angle <= -kPi) {
      angle += 2.0 * kPi;
    }
    return angle;
  }

  // 从四元数中提取平面运动需要的 yaw 偏航角。
  static double yawFromQuaternion(double x, double y, double z, double w)
  {
    const double siny_cosp = 2.0 * (w * z + x * y);
    const double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
    return std::atan2(siny_cosp, cosy_cosp);
  }

  // 获取适合放入文件名的当前时间字符串。
  std::string getCurrentTimeForFileName() const
  {
    auto now_time = std::chrono::system_clock::now();
    std::time_t now_c = std::chrono::system_clock::to_time_t(now_time);

    std::tm tm_time{};
    localtime_r(&now_c, &tm_time);

    std::ostringstream oss;
    oss << std::put_time(&tm_time, "%Y%m%d_%H%M%S");
    return oss.str();
  }

  // 获取带毫秒的当前时间字符串，用于写入 CSV 日志。
  std::string getCurrentTimeForCsv() const
  {
    auto now_time = std::chrono::system_clock::now();
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
      now_time.time_since_epoch()) % 1000;

    std::time_t now_c = std::chrono::system_clock::to_time_t(now_time);

    std::tm tm_time{};
    localtime_r(&now_c, &tm_time);

    std::ostringstream oss;
    oss << "'"
        << std::put_time(&tm_time, "%Y-%m-%d %H:%M:%S")
        << "."
        << std::setw(3)
        << std::setfill('0')
        << ms.count();

    return oss.str();
  }

  // 初始化 CSV 日志目录和文件，并写入固定表头。
  void initLog()
  {
    if (!enable_csv_log_) {
      return;
    }

    try {
      std::filesystem::create_directories(log_directory_);
    } catch (const std::filesystem::filesystem_error & e) {
      RCLCPP_WARN(
        get_logger(),
        "Failed to create log directory '%s': %s",
        log_directory_.c_str(),
        e.what());
    }

    const std::string file_name =
      log_directory_ + "/motion_control_log_" + getCurrentTimeForFileName() + ".csv";

    log_file_.open(file_name, std::ios::out);

    if (!log_file_.is_open()) {
      RCLCPP_ERROR(get_logger(), "Failed to open log file: %s", file_name.c_str());
      return;
    }

    RCLCPP_INFO(get_logger(), "Motion log file: %s", file_name.c_str());

    // CSV 表头必须与参考日志文件保持完全一致，方便后续脚本解析。
    log_file_ << "control_version,v1.0.0" << std::endl;
    log_file_ << "config,vfh_plus_log" << std::endl;
    log_file_
      << "time,"
      << "cmd_linear,"
      << "cmd_angular,"
      << "actual_linear,"
      << "actual_angular,"
      << "pos_x,"
      << "pos_y,"
      << "yaw,"
      << "progress_pct,"
      << "segment_index,"
      << "segment_total,"
      << "lookahead_x,"
      << "lookahead_y,"
      << "ref_x,"
      << "ref_y,"
      << "ref_yaw,"
      << "closest_x,"
      << "closest_y,"
      << "cross_track_error,"
      << "heading_error,"
      << "remaining_distance_m"
      << std::endl;
  }

  // 将当前控制命令、机器人状态和目标信息写入 CSV 日志。
  // 参数说明：
  // cmd：当前准备发布的速度命令。
  // goal_dist：机器人到目标点的剩余距离。
  // heading_error：目标方向或航向误差记录值。
  // robot_x：机器人在 odom 坐标系下的 x 坐标。
  // robot_y：机器人在 odom 坐标系下的 y 坐标。
  // robot_yaw：机器人在 odom 坐标系下的 yaw 朝向。
  // goal_x：目标点在 odom 坐标系下的 x 坐标。
  // goal_y：目标点在 odom 坐标系下的 y 坐标。
  // goal_yaw：目标位姿的 yaw 朝向。
  void writeLog(
    const geometry_msgs::msg::Twist & cmd,
    double goal_dist,
    double heading_error,
    double robot_x,
    double robot_y,
    double robot_yaw,
    double goal_x,
    double goal_y,
    double goal_yaw)
  {
    if (!log_file_.is_open()) {
      return;
    }

    log_file_
      << getCurrentTimeForCsv() << ","
      << std::fixed << std::setprecision(6)
      << cmd.linear.x << ","
      << cmd.angular.z << ","
      << actual_linear_ << ","
      << actual_angular_ << ","
      << robot_x << ","
      << robot_y << ","
      << robot_yaw << ","
      << 0.0 << ","
      << 0 << ","
      << 0 << ","
      << goal_x << ","
      << goal_y << ","
      << goal_x << ","
      << goal_y << ","
      << goal_yaw << ","
      << robot_x << ","
      << robot_y << ","
      << 0.0 << ","
      << heading_error << ","
      << goal_dist
      << std::endl;

    log_file_.flush();
  }

  // 激光雷达回调：缓存最新 LaserScan 数据。
  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)  // msg：最新接收到的激光雷达扫描消息
  {
    latest_scan_ = *msg;
    have_scan_ = true;
  }

  // 里程计回调：缓存最新里程计数据，并记录实际线速度和角速度。
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)  // msg：最新接收到的里程计消息
  {
    latest_odom_ = *msg;
    actual_linear_ = msg->twist.twist.linear.x;
    actual_angular_ = msg->twist.twist.angular.z;
    have_odom_ = true;
  }

  // 目标点回调：缓存新目标，并重置与上一目标相关的控制记忆。
  void goalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)  // msg：最新接收到的目标位姿消息
  {
    latest_goal_ = *msg;
    have_goal_ = true;
    goal_reached_reported_ = false;

    // 收到新目标后清空上一任务的转向记忆，避免旧方向影响新目标。
    have_last_selected_world_heading_ = false;
    have_last_binary_histogram_ = false;
    last_binary_histogram_.clear();
    last_cmd_linear_x_ = 0.0;
    last_cmd_angular_z_ = 0.0;

    const std::string & frame = msg->header.frame_id;
    if (!warned_goal_frame_ && !frame.empty() && frame != "odom") {
      warned_goal_frame_ = true;
      RCLCPP_WARN(
        get_logger(),
        "Received goal in frame '%s'. This simple controller assumes /goal_pose is in odom frame. "
        "Set RViz Fixed Frame to odom, or add TF transform support.",
        frame.c_str());
    }

    RCLCPP_INFO(
      get_logger(),
      "New goal: x=%.3f y=%.3f frame=%s",
      msg->pose.position.x,
      msg->pose.position.y,
      frame.c_str());
  }

  // 控制主循环：检查输入数据、执行 VFH* 方向选择、生成速度命令并发布可视化信息。
  void controlLoop()
  {
    if (!have_scan_ || !have_odom_) {
      publishStop();
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 3000,
        "Waiting for scan and odom...");
      return;
    }

    if (!have_goal_) {
      publishStop();
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 3000,
        "Waiting for a goal on %s. In RViz use 2D Goal Pose with Fixed Frame=odom.",
        goal_topic_.c_str());
      return;
    }

    const auto & pose = latest_odom_.pose.pose;
    const double robot_x = pose.position.x;
    const double robot_y = pose.position.y;
    const double robot_yaw = yawFromQuaternion(
      pose.orientation.x,
      pose.orientation.y,
      pose.orientation.z,
      pose.orientation.w);

    const double goal_x = latest_goal_.pose.position.x;
    const double goal_y = latest_goal_.pose.position.y;
    const double goal_yaw = yawFromQuaternion(
      latest_goal_.pose.orientation.x,
      latest_goal_.pose.orientation.y,
      latest_goal_.pose.orientation.z,
      latest_goal_.pose.orientation.w);
    const double dx_world = goal_x - robot_x;
    const double dy_world = goal_y - robot_y;
    const double distance_to_goal = std::hypot(dx_world, dy_world);
    const double goal_yaw_error = normalizeAngle(goal_yaw - robot_yaw);

    if (distance_to_goal <= goal_tolerance_) {
      if (std::abs(goal_yaw_error) > goal_angle_tolerance_) {
        geometry_msgs::msg::Twist cmd;
        cmd.angular.z = clampValue(
          goal_align_angular_gain_ * goal_yaw_error,
          -max_angular_velocity_,
          max_angular_velocity_);
        last_cmd_linear_x_ = 0.0;
        last_cmd_angular_z_ = cmd.angular.z;
        last_planned_path_.clear();
        cmd_pub_->publish(cmd);
        publishPlannedPath(last_planned_path_, robot_x, robot_y, robot_yaw);
        if (publish_markers_) {
          publishMarkers(0.0, goal_yaw_error, distance_to_goal, true);
        }
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 1500,
          "Goal position reached. Aligning heading, yaw_error=%.3f rad",
          goal_yaw_error);
      } else {
        publishStop();
        last_planned_path_.clear();
        publishPlannedPath(last_planned_path_, robot_x, robot_y, robot_yaw);
        if (!goal_reached_reported_) {
          goal_reached_reported_ = true;
          RCLCPP_INFO(
            get_logger(),
            "Goal reached. distance=%.3f m yaw_error=%.3f rad",
            distance_to_goal,
            goal_yaw_error);
        }
        if (publish_markers_) {
          publishMarkers(0.0, 0.0, 0.0, true);
        }
      }
      return;
    }

    // 将 odom 坐标系中的目标点转换到机器人 base_link 局部坐标系。
    const double c = std::cos(robot_yaw);
    const double s = std::sin(robot_yaw);
    const double goal_rx = c * dx_world + s * dy_world;
    const double goal_ry = -s * dx_world + c * dy_world;

    const std::vector<ObstaclePoint> obstacles = scanToObstaclePoints();

    double selected_alpha = 0.0;
    const bool found_direction = findBestDirection(
      obstacles, goal_rx, goal_ry, robot_yaw, selected_alpha);

    geometry_msgs::msg::Twist cmd;
    if (!found_direction) {
      const double target_alpha = std::atan2(goal_ry, goal_rx);
      cmd.linear.x = 0.0;
      last_cmd_linear_x_ = 0.0;
      cmd.angular.z = chooseEscapeDirection(obstacles, target_alpha) * escape_angular_velocity_;
      last_planned_path_.clear();
      publishPlannedPath(last_planned_path_, robot_x, robot_y, robot_yaw);
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "No safe VFH* valley found. Rotating in place.");
      cmd_pub_->publish(cmd);
      if (publish_markers_) {
        publishMarkers(target_alpha, selected_alpha, distance_to_goal, false);
      }
      return;
    }

    // 使用上一周期选中的世界坐标航向来平滑当前选中方向。
    // 不能直接平滑相对角，因为机器人旋转后，上一周期相对角已经不在同一参考坐标系中。
    if (have_last_selected_world_heading_) {
      const double previous_alpha_in_current_frame =
        normalizeAngle(last_selected_world_heading_ - robot_yaw);
      const double delta = normalizeAngle(selected_alpha - previous_alpha_in_current_frame);
      selected_alpha = normalizeAngle(
        previous_alpha_in_current_frame + selected_angle_filter_gain_ * delta);
    }

    if (std::abs(selected_alpha) < heading_deadband_) {
      selected_alpha = 0.0;
    }

    last_selected_world_heading_ = normalizeAngle(robot_yaw + selected_alpha);
    have_last_selected_world_heading_ = true;

    // 仅用于可视化：发布当前选中的 VFH* 前向搜索路径。
    // 该路径不会反馈到控制器中，因此不会改变实际运动控制逻辑。
    last_planned_path_ = buildPlannedPath(obstacles, goal_rx, goal_ry, selected_alpha);
    publishPlannedPath(last_planned_path_, robot_x, robot_y, robot_yaw);

    const double target_alpha = std::atan2(goal_ry, goal_rx);
    const double abs_heading_error = std::abs(normalizeAngle(selected_alpha));
    double linear_scale = std::max(0.0, std::cos(std::min(abs_heading_error, kPi / 2.0)));

    if (abs_heading_error > heading_slowdown_angle_) {
      linear_scale = 0.0;
    }

    if (distance_to_goal < slow_down_distance_) {
      linear_scale *= clampValue(distance_to_goal / slow_down_distance_, 0.0, 1.0);
    }

    const double front_min = frontMinRange(front_avoidance_angle_, front_slow_distance_);
    if (front_min < front_slow_distance_) {
      const double front_scale = clampValue(
        (front_min - stop_distance_) /
        std::max(1.0e-3, front_slow_distance_ - stop_distance_),
        0.0,
        1.0);
      linear_scale = std::min(linear_scale, front_scale);
    }

    if (front_min < stop_distance_) {
      linear_scale = 0.0;
    }

    double target_linear_x = max_linear_velocity_ * linear_scale;
    if (target_linear_x > 0.0 && target_linear_x < min_linear_velocity_) {
      target_linear_x = min_linear_velocity_;
    }

    if (target_linear_x <= 1.0e-4) {
      cmd.linear.x = 0.0;
    } else {
      const double linear_filter_gain = target_linear_x < last_cmd_linear_x_ ?
        std::max(0.65, linear_velocity_filter_gain_) : linear_velocity_filter_gain_;
      cmd.linear.x = last_cmd_linear_x_ +
        linear_filter_gain * (target_linear_x - last_cmd_linear_x_);
      cmd.linear.x = clampValue(cmd.linear.x, 0.0, max_linear_velocity_);
    }
    last_cmd_linear_x_ = cmd.linear.x;

    double target_angular_z = clampValue(
      angular_gain_ * normalizeAngle(selected_alpha),
      -max_angular_velocity_,
      max_angular_velocity_);

    if (std::abs(selected_alpha) < heading_deadband_) {
      target_angular_z = 0.0;
    }

    cmd.angular.z = last_cmd_angular_z_ +
      angular_velocity_filter_gain_ * (target_angular_z - last_cmd_angular_z_);

    if (std::abs(cmd.angular.z) < 0.02) {
      cmd.angular.z = 0.0;
    }

    last_cmd_angular_z_ = cmd.angular.z;

    cmd_pub_->publish(cmd);

    writeLog(
      cmd,
      distance_to_goal,
      target_alpha,
      robot_x,
      robot_y,
      robot_yaw,
      goal_x,
      goal_y,
      goal_yaw);

    if (publish_markers_) {
      publishMarkers(target_alpha, selected_alpha, distance_to_goal, true);
    }
  }

  // 发布零速度命令，并清空上一周期速度记忆。
  void publishStop()
  {
    geometry_msgs::msg::Twist cmd;
    last_cmd_linear_x_ = 0.0;
    last_cmd_angular_z_ = 0.0;
    cmd_pub_->publish(cmd);
  }

  // 将 LaserScan 极坐标数据转换为 base_link 坐标系下的障碍点集合。
  std::vector<ObstaclePoint> scanToObstaclePoints() const
  {
    std::vector<ObstaclePoint> points;
    if (!have_scan_) {
      return points;
    }

    points.reserve(latest_scan_.ranges.size());

    for (std::size_t i = 0; i < latest_scan_.ranges.size(); ++i) {
      const float raw_range = latest_scan_.ranges[i];
      if (!std::isfinite(raw_range)) {
        continue;
      }

      const double r = static_cast<double>(raw_range);
      if (r < std::max(laser_min_range_, static_cast<double>(latest_scan_.range_min)) ||
          r > std::min(influence_distance_, static_cast<double>(latest_scan_.range_max)))
      {
        continue;
      }

      const double angle = static_cast<double>(latest_scan_.angle_min) +
        static_cast<double>(i) * static_cast<double>(latest_scan_.angle_increment);

      // 当前 URDF 中 laser_link 的 rpy 为 0 0 0，因此 LaserScan 的 x 轴表示正前方。
      // 通过 laser_x_offset 和 laser_y_offset 将扫描点近似转换到 base_link 坐标系。
      points.push_back({
        laser_x_offset_ + r * std::cos(angle),
        laser_y_offset_ + r * std::sin(angle)
      });
    }

    return points;
  }

  // 将相对角度映射到直方图扇区编号。
  int angleToSector(double angle) const  // angle：需要映射到扇区的相对角度
  {
    const double a = normalizeAngle(angle);
    int sector = static_cast<int>(std::floor((a + kPi) / sector_width_));
    if (sector < 0) {
      sector = 0;
    }
    if (sector >= sector_count_) {
      sector = sector_count_ - 1;
    }
    return sector;
  }

  // 计算某个直方图扇区中心对应的相对角度。
  double sectorCenterAngle(int sector) const  // sector：需要计算中心角的扇区编号
  {
    const double a = -kPi + (static_cast<double>(sector) + 0.5) * sector_width_;
    return normalizeAngle(a);
  }

  // 计算循环数组索引，保证扇区编号在 [0, sector_count_) 内。
  int circularIndex(int index) const  // index：可能越界的原始扇区索引
  {
    int out = index % sector_count_;
    if (out < 0) {
      out += sector_count_;
    }
    return out;
  }

  // 计算一个空闲区间包含的扇区数量，支持跨边界区间。
  int intervalLength(const Interval & interval) const  // interval：需要计算长度的空闲区间
  {
    if (interval.end >= interval.start) {
      return interval.end - interval.start + 1;
    }
    return sector_count_ - interval.start + interval.end + 1;
  }

  // 获取空闲区间内指定偏移位置对应的真实扇区编号。
  int intervalIndexAt(const Interval & interval, int offset) const  // interval：空闲区间；offset：区间内偏移量
  {
    return circularIndex(interval.start + offset);
  }

  // 判断某个扇区是否位于给定空闲区间内。
  bool sectorInsideInterval(int sector, const Interval & interval) const  // sector：待判断扇区；interval：目标空闲区间
  {
    if (interval.start <= interval.end) {
      return sector >= interval.start && sector <= interval.end;
    }
    return sector >= interval.start || sector <= interval.end;
  }

  // 根据障碍点构建并平滑极坐标障碍物直方图。
  // 参数说明：
  // obstacles：机器人局部/模拟坐标系中的障碍点集合。
  // pose_x：模拟机器人位置的 x 坐标。
  // pose_y：模拟机器人位置的 y 坐标。
  // pose_yaw：模拟机器人当前 yaw 朝向。
  std::vector<double> buildHistogram(
    const std::vector<ObstaclePoint> & obstacles,
    double pose_x,
    double pose_y,
    double pose_yaw) const
  {
    std::vector<double> histogram(static_cast<std::size_t>(sector_count_), 0.0);
    const double inflated_radius = robot_radius_ + safety_margin_;

    for (const auto & obstacle : obstacles) {
      const double dx = obstacle.x - pose_x;
      const double dy = obstacle.y - pose_y;
      const double distance = std::hypot(dx, dy);

      if (distance < 1.0e-4 || distance > influence_distance_) {
        continue;
      }

      const double rel_angle = normalizeAngle(std::atan2(dy, dx) - pose_yaw);
      const int center_sector = angleToSector(rel_angle);

      const double distance_ratio = clampValue(
        (distance - laser_min_range_) /
        std::max(1.0e-3, influence_distance_ - laser_min_range_),
        0.0,
        1.0);
      const double adaptive_inflated_radius = inflated_radius * (1.0 - 0.35 * distance_ratio);
      const double width_angle = std::asin(
        clampValue(adaptive_inflated_radius / std::max(distance, adaptive_inflated_radius), 0.0, 1.0));
      const int expand = std::max(0, static_cast<int>(std::ceil(width_angle / sector_width_)));

      const double strength = std::pow(
        clampValue(
          (influence_distance_ - distance) /
          std::max(1.0e-3, influence_distance_ - laser_min_range_),
          0.0,
          1.0),
        histogram_distance_power_);

      for (int offset = -expand; offset <= expand; ++offset) {
        const int sector = circularIndex(center_sector + offset);
        const double attenuation = std::max(0.35, 1.0 - 0.18 * std::abs(offset));
        histogram[static_cast<std::size_t>(sector)] = std::max(
          histogram[static_cast<std::size_t>(sector)],
          strength * attenuation);
      }
    }

    return smoothHistogram(histogram);
  }

  // 对直方图做三点加权平滑，降低单点噪声影响。
  std::vector<double> smoothHistogram(const std::vector<double> & histogram) const
  {
    std::vector<double> out = histogram;
    for (int i = 0; i < sector_count_; ++i) {
      const double left = histogram[static_cast<std::size_t>(circularIndex(i - 1))];
      const double center = histogram[static_cast<std::size_t>(i)];
      const double right = histogram[static_cast<std::size_t>(circularIndex(i + 1))];
      out[static_cast<std::size_t>(i)] = 0.25 * left + 0.50 * center + 0.25 * right;
    }
    return out;
  }

  // 将连续值直方图转换为双阈值/滞回式二值直方图。
  // false 表示空闲扇区，true 表示被障碍物占用。
  std::vector<bool> buildBinaryHistogram(
    const std::vector<double> & histogram,
    const std::vector<bool> * previous_binary_histogram = nullptr) const
  {
    std::vector<bool> binary_histogram(static_cast<std::size_t>(sector_count_), false);
    const bool can_use_previous =
      previous_binary_histogram != nullptr &&
      previous_binary_histogram->size() == static_cast<std::size_t>(sector_count_);

    for (int i = 0; i < sector_count_; ++i) {
      const double value = histogram[static_cast<std::size_t>(i)];

      if (value >= histogram_high_threshold_) {
        binary_histogram[static_cast<std::size_t>(i)] = true;
      } else if (value <= histogram_low_threshold_) {
        binary_histogram[static_cast<std::size_t>(i)] = false;
      } else if (can_use_previous) {
        binary_histogram[static_cast<std::size_t>(i)] =
          (*previous_binary_histogram)[static_cast<std::size_t>(i)];
      } else {
        binary_histogram[static_cast<std::size_t>(i)] =
          value >= histogram_threshold_;
      }
    }

    return binary_histogram;
  }

  // 从二值直方图中找出连续空闲谷区。
  std::vector<Interval> findFreeIntervals(const std::vector<bool> & binary_histogram) const
  {
    std::vector<bool> free(static_cast<std::size_t>(sector_count_), false);
    int free_count = 0;
    for (int i = 0; i < sector_count_; ++i) {
      free[static_cast<std::size_t>(i)] = !binary_histogram[static_cast<std::size_t>(i)];
      if (free[static_cast<std::size_t>(i)]) {
        ++free_count;
      }
    }

    std::vector<Interval> intervals;
    if (free_count == 0) {
      return intervals;
    }

    if (free_count == sector_count_) {
      intervals.push_back({0, sector_count_ - 1});
      return intervals;
    }

    int first_blocked = 0;
    for (int i = 0; i < sector_count_; ++i) {
      if (!free[static_cast<std::size_t>(i)]) {
        first_blocked = i;
        break;
      }
    }

    bool in_interval = false;
    int start = 0;

    for (int step = 1; step <= sector_count_; ++step) {
      const int idx = circularIndex(first_blocked + step);
      const bool is_free = free[static_cast<std::size_t>(idx)];

      if (is_free && !in_interval) {
        start = idx;
        in_interval = true;
      }

      const int next_idx = circularIndex(idx + 1);
      const bool next_free = free[static_cast<std::size_t>(next_idx)];

      if (in_interval && (!next_free || step == sector_count_)) {
        intervals.push_back({start, idx});
        in_interval = false;
      }
    }

    return intervals;
  }

  // 向候选方向列表加入角度，并避免与已有候选方向重复。
  void addCandidateUnique(std::vector<double> & candidates, double angle) const  // candidates：候选方向列表；angle：待加入角度
  {
    const double normalized = normalizeAngle(angle);
    for (const double existing : candidates) {
      if (std::abs(normalizeAngle(existing - normalized)) < 0.5 * sector_width_) {
        return;
      }
    }
    candidates.push_back(normalized);
  }

  // 根据空闲谷区和期望目标方向生成候选转向角。
  std::vector<double> generateCandidateAngles(
    const std::vector<bool> & binary_histogram,
    double preferred_relative_angle) const
  {
    std::vector<double> candidates;
    const std::vector<Interval> intervals = findFreeIntervals(binary_histogram);
    const int preferred_sector = angleToSector(preferred_relative_angle);

    for (const auto & interval : intervals) {
      const int len = intervalLength(interval);
      if (len < min_valley_width_) {
        continue;
      }

      const int center_sector = intervalIndexAt(interval, len / 2);
      addCandidateUnique(candidates, sectorCenterAngle(center_sector));

      // 谷区边缘方向有助于机器人贴边绕过障碍物。
      addCandidateUnique(candidates, sectorCenterAngle(intervalIndexAt(interval, 0)));
      addCandidateUnique(candidates, sectorCenterAngle(intervalIndexAt(interval, len - 1)));

      if (sectorInsideInterval(preferred_sector, interval)) {
        addCandidateUnique(candidates, preferred_relative_angle);
      }

      // 对较宽谷区额外保留稍微向内的边缘采样方向。
      if (len >= 5) {
        addCandidateUnique(candidates, sectorCenterAngle(intervalIndexAt(interval, 1)));
        addCandidateUnique(candidates, sectorCenterAngle(intervalIndexAt(interval, len - 2)));
      }
    }

    candidates.erase(
      std::remove_if(
        candidates.begin(),
        candidates.end(),
        [this](double angle) {
          return std::abs(normalizeAngle(angle)) > max_forward_candidate_angle_;
        }),
      candidates.end());

    std::sort(
      candidates.begin(),
      candidates.end(),
      [preferred_relative_angle](double a, double b) {
        const double ca = std::abs(normalizeAngle(a - preferred_relative_angle)) + 0.05 * std::abs(a);
        const double cb = std::abs(normalizeAngle(b - preferred_relative_angle)) + 0.05 * std::abs(b);
        return ca < cb;
      });

    if (static_cast<int>(candidates.size()) > max_candidates_per_level_) {
      candidates.resize(static_cast<std::size_t>(max_candidates_per_level_));
    }

    return candidates;
  }

  // 计算指定点到所有障碍点的最小距离。
  double pointClearance(  // 计算点到障碍物的净空距离
    double x,
    double y,
    const std::vector<ObstaclePoint> & obstacles) const
  {
    double best = std::numeric_limits<double>::infinity();
    for (const auto & obstacle : obstacles) {
      const double d = std::hypot(obstacle.x - x, obstacle.y - y);
      if (d < best) {
        best = d;
      }
    }
    return best;
  }

  // 计算线段到所有障碍点的最小距离，用于轨迹碰撞检查。
  // 参数说明：
  // x0：检查线段起点 x 坐标。
  // y0：检查线段起点 y 坐标。
  // x1：检查线段终点 x 坐标。
  // y1：检查线段终点 y 坐标。
  // obstacles：用于距离检查的障碍点集合。
  double segmentClearance(
    double x0,
    double y0,
    double x1,
    double y1,
    const std::vector<ObstaclePoint> & obstacles) const
  {
    double best = std::numeric_limits<double>::infinity();
    const double vx = x1 - x0;
    const double vy = y1 - y0;
    const double len2 = vx * vx + vy * vy;

    for (const auto & obstacle : obstacles) {
      double t = 0.0;
      if (len2 > 1.0e-9) {
        t = ((obstacle.x - x0) * vx + (obstacle.y - y0) * vy) / len2;
        t = clampValue(t, 0.0, 1.0);
      }
      const double closest_x = x0 + t * vx;
      const double closest_y = y0 + t * vy;
      best = std::min(best, std::hypot(obstacle.x - closest_x, obstacle.y - closest_y));
    }

    return best;
  }

  // 计算硬碰撞检查使用的最小安全净空距离。
  double criticalPathClearance() const  // 返回硬碰撞检查净空阈值
  {
    return robot_radius_ + safety_margin_ + critical_clearance_margin_;
  }

  // 计算规划偏好使用的期望安全净空距离。
  double desiredPathClearance() const  // 返回规划偏好净空阈值
  {
    return robot_radius_ + safety_margin_ + avoidance_clearance_;
  }

  // 根据目标距离和规划参数确定前向碰撞检查距离。
  double forwardCheckDistance(double distance_to_goal) const  // distance_to_goal：当前模拟位姿到目标的距离
  {
    const double horizon = std::max(
      trajectory_check_distance_,
      std::max(avoidance_distance_, lookahead_step_distance_));
    return std::min(distance_to_goal, horizon);
  }

  // 构造用于 RViz 展示的 VFH* 前向预测路径。
  // 参数说明：
  // obstacles：当前扫描得到的障碍点集合。
  // goal_x：目标点在机器人局部坐标系下的 x 坐标。
  // goal_y：目标点在机器人局部坐标系下的 y 坐标。
  // selected_alpha：当前控制周期选中的相对转向角。
  std::vector<geometry_msgs::msg::Point> buildPlannedPath(
    const std::vector<ObstaclePoint> & obstacles,
    double goal_x,
    double goal_y,
    double selected_alpha) const
  {
    std::vector<geometry_msgs::msg::Point> path;

    geometry_msgs::msg::Point start;
    start.x = 0.0;
    start.y = 0.0;
    start.z = 0.18;
    path.push_back(start);

    double pose_x = 0.0;
    double pose_y = 0.0;
    double pose_yaw = 0.0;
    double previous_heading = selected_alpha;
    std::vector<bool> previous_binary_histogram;

    for (int level = 0; level < lookahead_depth_; ++level) {
      const double distance_to_goal = std::hypot(goal_x - pose_x, goal_y - pose_y);
      if (distance_to_goal <= goal_tolerance_) {
        break;
      }

      const double target_heading = std::atan2(goal_y - pose_y, goal_x - pose_x);
      const double preferred_relative = normalizeAngle(target_heading - pose_yaw);
      const std::vector<double> histogram = buildHistogram(obstacles, pose_x, pose_y, pose_yaw);
      const std::vector<bool> binary_histogram = buildBinaryHistogram(
        histogram,
        previous_binary_histogram.empty() ? nullptr : &previous_binary_histogram);

      std::vector<double> candidates;
      if (level == 0) {
        candidates.push_back(normalizeAngle(selected_alpha));
      } else {
        candidates = generateCandidateAngles(binary_histogram, preferred_relative);
      }

      if (candidates.empty()) {
        break;
      }

      const double step = std::min(lookahead_step_distance_, distance_to_goal);
      double best_cost = kInf;
      bool found = false;
      double best_next_x = pose_x;
      double best_next_y = pose_y;
      double best_heading = pose_yaw;

      for (const double alpha : candidates) {
        const double new_heading = normalizeAngle(pose_yaw + alpha);
        const double next_x = pose_x + step * std::cos(new_heading);
        const double next_y = pose_y + step * std::sin(new_heading);
        const double probe_distance = forwardCheckDistance(distance_to_goal);
        const double probe_x = pose_x + probe_distance * std::cos(new_heading);
        const double probe_y = pose_y + probe_distance * std::sin(new_heading);
        const double next_distance_to_goal = std::hypot(goal_x - next_x, goal_y - next_y);
        const double progress = distance_to_goal - next_distance_to_goal;

        const double clearance = segmentClearance(pose_x, pose_y, next_x, next_y, obstacles);
        const double path_clearance = segmentClearance(pose_x, pose_y, probe_x, probe_y, obstacles);
        if (std::isfinite(path_clearance) && path_clearance < criticalPathClearance()) {
          continue;
        }

        double cost = immediateCost(
          pose_yaw,
          new_heading,
          previous_heading,
          target_heading,
          alpha,
          clearance,
          progress);

        if (std::isfinite(path_clearance)) {
          const double path_free_space = std::max(0.05, path_clearance - criticalPathClearance());
          cost += weight_path_obstacle_ / path_free_space;
          if (path_clearance < desiredPathClearance()) {
            const double deficit = desiredPathClearance() - path_clearance;
            cost += weight_path_obstacle_ * 6.0 * deficit * deficit;
          }
        }

        const double progress_deficit = std::max(0.0, min_progress_step_ - progress);
        cost += progress_soft_penalty_ * progress_deficit * progress_deficit;

        const double reverse_penalty =
          std::max(0.0, std::abs(normalizeAngle(alpha - preferred_relative)) - (kPi / 2.0));
        cost += weight_reverse_ * reverse_penalty * reverse_penalty;

        const int remaining_depth = lookahead_depth_ - level - 1;
        if (remaining_depth > 0) {
          cost += lookahead_discount_ * evaluateLookahead(
            obstacles,
            goal_x,
            goal_y,
            next_x,
            next_y,
            new_heading,
            new_heading,
            binary_histogram,
            remaining_depth);
        }

        if (cost < best_cost) {
          best_cost = cost;
          best_next_x = next_x;
          best_next_y = next_y;
          best_heading = new_heading;
          found = true;
        }
      }

      if (!found) {
        break;
      }

      geometry_msgs::msg::Point point;
      point.x = best_next_x;
      point.y = best_next_y;
      point.z = 0.18;
      path.push_back(point);

      pose_x = best_next_x;
      pose_y = best_next_y;
      previous_heading = best_heading;
      pose_yaw = best_heading;
      previous_binary_histogram = binary_histogram;
    }

    if (path.size() < 2U) {
      path.clear();
    }

    return path;
  }

  // 将 base_link 下的预测路径转换到 odom 坐标系并发布。
  // 参数说明：
  // planned_path_base：base_link 坐标系下的预测路径点。
  // robot_x：机器人在 odom 坐标系下的 x 坐标。
  // robot_y：机器人在 odom 坐标系下的 y 坐标。
  // robot_yaw：机器人在 odom 坐标系下的 yaw 朝向。
  void publishPlannedPath(
    const std::vector<geometry_msgs::msg::Point> & planned_path_base,
    double robot_x,
    double robot_y,
    double robot_yaw) const
  {
    if (!planned_path_pub_) {
      return;
    }

    nav_msgs::msg::Path path_msg;
    path_msg.header.frame_id = "odom";
    path_msg.header.stamp = now();

    const double c = std::cos(robot_yaw);
    const double s = std::sin(robot_yaw);

    for (std::size_t i = 0; i < planned_path_base.size(); ++i) {
      const auto & p_base = planned_path_base[i];

      geometry_msgs::msg::PoseStamped pose;
      pose.header = path_msg.header;
      pose.pose.position.x = robot_x + c * p_base.x - s * p_base.y;
      pose.pose.position.y = robot_y + s * p_base.x + c * p_base.y;
      pose.pose.position.z = 0.02;

      double yaw = robot_yaw;
      if (i + 1U < planned_path_base.size()) {
        const auto & next_base = planned_path_base[i + 1U];
        yaw = robot_yaw + std::atan2(next_base.y - p_base.y, next_base.x - p_base.x);
      } else if (i > 0U) {
        const auto & prev_base = planned_path_base[i - 1U];
        yaw = robot_yaw + std::atan2(p_base.y - prev_base.y, p_base.x - prev_base.x);
      }

      pose.pose.orientation.z = std::sin(0.5 * yaw);
      pose.pose.orientation.w = std::cos(0.5 * yaw);
      path_msg.poses.push_back(pose);
    }

    planned_path_pub_->publish(path_msg);
  }

  // 计算单步候选方向的即时综合代价。
  // 参数说明：
  // current_yaw：当前 yaw 朝向，目前保留用于接口可读性和后续扩展。
  // new_heading：候选动作后的新航向。
  // previous_heading：上一层或上一周期的参考航向。
  // target_heading：指向目标点的期望航向。
  // relative_turn_angle：当前候选方向对应的相对转角。
  // clearance：候选短路径到障碍物的最小距离。
  // progress：候选动作朝目标减少的距离。
  double immediateCost(
    double current_yaw,
    double new_heading,
    double previous_heading,
    double target_heading,
    double relative_turn_angle,
    double clearance,
    double progress) const
  {
    const double target_cost = std::abs(normalizeAngle(new_heading - target_heading));
    const double smooth_cost = std::abs(normalizeAngle(new_heading - previous_heading));
    const double turn_cost = std::abs(normalizeAngle(relative_turn_angle));

    double obstacle_cost = 0.0;
    if (std::isfinite(clearance)) {
      const double free_space = std::max(0.05, clearance - robot_radius_);
      obstacle_cost = 1.0 / free_space;
    }

    // current_yaw 被保留在函数参数中，便于理解接口并为后续扩展预留。
    (void)current_yaw;

    return weight_target_ * target_cost +
      weight_smooth_ * smooth_cost +
      weight_turn_ * turn_cost +
      weight_obstacle_ * obstacle_cost -
      weight_progress_ * progress;
  }

  // 递归评估多步前向搜索代价，用于 VFH* 方向选择。
  // 参数说明：
  // obstacles：用于前向搜索的障碍点集合。
  // goal_x：目标点 x 坐标。
  // goal_y：目标点 y 坐标。
  // pose_x：模拟机器人当前位置 x 坐标。
  // pose_y：模拟机器人当前位置 y 坐标。
  // pose_yaw：模拟机器人当前 yaw 朝向。
  // previous_heading：上一层搜索选中的航向。
  // depth：剩余递归搜索深度。
  double evaluateLookahead(
    const std::vector<ObstaclePoint> & obstacles,
    double goal_x,
    double goal_y,
    double pose_x,
    double pose_y,
    double pose_yaw,
    double previous_heading,
    const std::vector<bool> & previous_binary_histogram,
    int depth) const
  {
    if (depth <= 0) {
      return 0.0;
    }

    const double distance_to_goal = std::hypot(goal_x - pose_x, goal_y - pose_y);
    if (distance_to_goal <= goal_tolerance_) {
      return 0.0;
    }

    const double target_heading = std::atan2(goal_y - pose_y, goal_x - pose_x);
    const double preferred_relative = normalizeAngle(target_heading - pose_yaw);
    const std::vector<double> histogram = buildHistogram(obstacles, pose_x, pose_y, pose_yaw);
    const std::vector<bool> binary_histogram = buildBinaryHistogram(
      histogram, &previous_binary_histogram);
    const std::vector<double> candidates = generateCandidateAngles(binary_histogram, preferred_relative);

    if (candidates.empty()) {
      return kInf;
    }

    const double step = std::min(lookahead_step_distance_, distance_to_goal);
    double best = kInf;

    for (const double alpha : candidates) {
      const double new_heading = normalizeAngle(pose_yaw + alpha);
      const double next_x = pose_x + step * std::cos(new_heading);
      const double next_y = pose_y + step * std::sin(new_heading);
      const double probe_distance = forwardCheckDistance(distance_to_goal);
      const double probe_x = pose_x + probe_distance * std::cos(new_heading);
      const double probe_y = pose_y + probe_distance * std::sin(new_heading);
      const double next_distance_to_goal = std::hypot(goal_x - next_x, goal_y - next_y);
      const double progress = distance_to_goal - next_distance_to_goal;

      const double clearance = segmentClearance(pose_x, pose_y, next_x, next_y, obstacles);
      const double path_clearance = segmentClearance(pose_x, pose_y, probe_x, probe_y, obstacles);
      if (std::isfinite(path_clearance) && path_clearance < criticalPathClearance()) {
        continue;
      }

      double cost = immediateCost(
        pose_yaw,
        new_heading,
        previous_heading,
        target_heading,
        alpha,
        clearance,
        progress);

      if (std::isfinite(path_clearance)) {
        const double path_free_space = std::max(0.05, path_clearance - criticalPathClearance());
        cost += weight_path_obstacle_ / path_free_space;
        if (path_clearance < desiredPathClearance()) {
          const double deficit = desiredPathClearance() - path_clearance;
          cost += weight_path_obstacle_ * 6.0 * deficit * deficit;
        }
      }

      const double progress_deficit = std::max(0.0, min_progress_step_ - progress);
      cost += progress_soft_penalty_ * progress_deficit * progress_deficit;

      const double reverse_penalty =
        std::max(0.0, std::abs(normalizeAngle(alpha - preferred_relative)) - (kPi / 2.0));
      cost += weight_reverse_ * reverse_penalty * reverse_penalty;

      cost += lookahead_discount_ * evaluateLookahead(
        obstacles,
        goal_x,
        goal_y,
        next_x,
        next_y,
        new_heading,
        new_heading,
        binary_histogram,
        depth - 1);

      if (cost < best) {
        best = cost;
      }
    }

    return best;
  }

  // 在所有候选谷区中选择总代价最低的安全运动方向。
  // 参数说明：
  // obstacles：当前激光扫描转换得到的障碍点集合。
  // goal_x：目标点在机器人局部坐标系下的 x 坐标。
  // goal_y：目标点在机器人局部坐标系下的 y 坐标。
  // robot_yaw：机器人在世界/odom 坐标系下的 yaw 朝向。
  // best_alpha：输出参数，保存最终选中的相对转向角。
  bool findBestDirection(
    const std::vector<ObstaclePoint> & obstacles,
    double goal_x,
    double goal_y,
    double robot_yaw,
    double & best_alpha)
  {
    const double distance_to_goal = std::hypot(goal_x, goal_y);
    if (distance_to_goal <= goal_tolerance_) {
      best_alpha = 0.0;
      return true;
    }

    const double target_heading = std::atan2(goal_y, goal_x);
    const double target_heading_world = normalizeAngle(robot_yaw + target_heading);
    const double previous_heading_world = have_last_selected_world_heading_ ?
      last_selected_world_heading_ : target_heading_world;
    const double previous_alpha_in_current_frame =
      normalizeAngle(previous_heading_world - robot_yaw);

    const std::vector<double> histogram = buildHistogram(obstacles, 0.0, 0.0, 0.0);
    const std::vector<bool> binary_histogram = buildBinaryHistogram(
      histogram,
      have_last_binary_histogram_ ? &last_binary_histogram_ : nullptr);
    const std::vector<double> candidates = generateCandidateAngles(binary_histogram, target_heading);
    last_binary_histogram_ = binary_histogram;
    have_last_binary_histogram_ = true;

    if (candidates.empty()) {
      return false;
    }

    const double step = std::min(lookahead_step_distance_, distance_to_goal);
    double best_cost = kInf;
    bool found = false;

    for (const double alpha : candidates) {
      const double new_heading = normalizeAngle(alpha);
      const double next_x = step * std::cos(new_heading);
      const double next_y = step * std::sin(new_heading);
      const double probe_distance = forwardCheckDistance(distance_to_goal);
      const double probe_x = probe_distance * std::cos(new_heading);
      const double probe_y = probe_distance * std::sin(new_heading);
      const double next_distance_to_goal = std::hypot(goal_x - next_x, goal_y - next_y);
      const double progress = distance_to_goal - next_distance_to_goal;

      const double clearance = segmentClearance(0.0, 0.0, next_x, next_y, obstacles);
      const double path_clearance = segmentClearance(0.0, 0.0, probe_x, probe_y, obstacles);
      if (std::isfinite(path_clearance) && path_clearance < criticalPathClearance()) {
        continue;
      }

      const double new_heading_world = normalizeAngle(robot_yaw + new_heading);

      double cost = immediateCost(
        0.0,
        new_heading_world,
        previous_heading_world,
        target_heading_world,
        alpha,
        clearance,
        progress);

      if (std::isfinite(path_clearance)) {
        const double path_free_space = std::max(0.05, path_clearance - criticalPathClearance());
        cost += weight_path_obstacle_ / path_free_space;
        if (path_clearance < desiredPathClearance()) {
          const double deficit = desiredPathClearance() - path_clearance;
          cost += weight_path_obstacle_ * 6.0 * deficit * deficit;
        }
      }

      const double progress_deficit = std::max(0.0, min_progress_step_ - progress);
      cost += progress_soft_penalty_ * progress_deficit * progress_deficit;

      const double reverse_penalty =
        std::max(0.0, std::abs(normalizeAngle(alpha - target_heading)) - (kPi / 2.0));
      cost += weight_reverse_ * reverse_penalty * reverse_penalty;

      const double switch_amount =
        std::abs(normalizeAngle(alpha - previous_alpha_in_current_frame));
      if (switch_amount > 0.25) {
        cost += direction_switch_penalty_ * switch_amount;
      }

      if (lookahead_depth_ > 1) {
        cost += lookahead_discount_ * evaluateLookahead(
          obstacles,
          goal_x,
          goal_y,
          next_x,
          next_y,
          new_heading,
          new_heading,
          binary_histogram,
          lookahead_depth_ - 1);
      }

      if (cost < best_cost) {
        best_cost = cost;
        best_alpha = alpha;
        found = true;
      }
    }

    return found;
  }

  // 计算机器人前方指定角度和距离范围内的最近障碍距离。
  double frontMinRange(double half_angle = -1.0, double max_distance = -1.0) const  // half_angle：前方检测半角；max_distance：检测最大距离
  {
    if (!have_scan_) {
      return std::numeric_limits<double>::infinity();
    }

    double best = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < latest_scan_.ranges.size(); ++i) {
      const float raw_range = latest_scan_.ranges[i];
      if (!std::isfinite(raw_range)) {
        continue;
      }

      const double angle = static_cast<double>(latest_scan_.angle_min) +
        static_cast<double>(i) * static_cast<double>(latest_scan_.angle_increment);

      const double angle_limit = half_angle > 0.0 ? half_angle : front_stop_angle_;
      if (std::abs(normalizeAngle(angle)) > angle_limit) {
        continue;
      }

      const double r = static_cast<double>(raw_range);
      const double range_limit = max_distance > 0.0 ?
        std::min(max_distance, static_cast<double>(latest_scan_.range_max)) :
        static_cast<double>(latest_scan_.range_max);
      if (r >= latest_scan_.range_min && r <= range_limit) {
        best = std::min(best, r);
      }
    }

    return best;
  }

  // 当找不到安全谷区时，根据左右障碍密度选择原地脱困旋转方向。
  double chooseEscapeDirection(  // 根据左右障碍密度选择脱困旋转方向
    const std::vector<ObstaclePoint> & obstacles,
    double target_alpha) const
  {
    const std::vector<double> histogram = buildHistogram(obstacles, 0.0, 0.0, 0.0);

    double left_sum = 0.0;
    double right_sum = 0.0;
    for (int i = 0; i < sector_count_; ++i) {
      const double a = sectorCenterAngle(i);
      if (a >= 0.0) {
        left_sum += histogram[static_cast<std::size_t>(i)];
      } else {
        right_sum += histogram[static_cast<std::size_t>(i)];
      }
    }

    if (std::abs(target_alpha) > 1.0) {
      return target_alpha >= 0.0 ? 1.0 : -1.0;
    }

    // angular.z 为正表示向左转，脱困时选择直方图密度更低的一侧旋转。
    return left_sum <= right_sum ? 1.0 : -1.0;
  }

  // 发布 RViz 可视化标记，包括目标方向、选中方向和预测路径。
  // 参数说明：
  // target_alpha：直接指向目标点的相对角度。
  // selected_alpha：VFH* 最终选中的相对运动方向。
  // distance_to_goal：机器人到目标点的剩余距离。
  // valid：当前选中方向是否有效。
  void publishMarkers(
    double target_alpha,
    double selected_alpha,
    double distance_to_goal,
    bool valid) const
  {
    visualization_msgs::msg::MarkerArray array;

    visualization_msgs::msg::Marker clear;
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    array.markers.push_back(clear);

    array.markers.push_back(makeArrowMarker(
      1,
      "target_direction",
      target_alpha,
      0.65,
      0.05,
      0.10,
      1.0,
      1.0,
      "target"));

    if (valid) {
      array.markers.push_back(makeArrowMarker(
        2,
        "selected_direction",
        selected_alpha,
        0.85,
        0.10,
        1.0,
        0.10,
        1.0,
        "selected"));
      if (last_planned_path_.size() >= 2U) {
        visualization_msgs::msg::Marker path_marker;
        path_marker.header.frame_id = "base_link";
        path_marker.header.stamp = now();
        path_marker.ns = "vfh_star";
        path_marker.id = 4;
        path_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
        path_marker.action = visualization_msgs::msg::Marker::ADD;
        path_marker.pose.orientation.w = 1.0;
        path_marker.scale.x = 0.035;
        path_marker.color.r = 0.10;
        path_marker.color.g = 0.70;
        path_marker.color.b = 1.0;
        path_marker.color.a = 1.0;
        path_marker.points = last_planned_path_;
        path_marker.lifetime = rclcpp::Duration::from_seconds(0.25);
        array.markers.push_back(path_marker);
      }

    }

    visualization_msgs::msg::Marker text;
    text.header.frame_id = "base_link";
    text.header.stamp = now();
    text.ns = "vfh_star";
    text.id = 3;
    text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    text.action = visualization_msgs::msg::Marker::ADD;
    text.pose.position.x = 0.0;
    text.pose.position.y = 0.0;
    text.pose.position.z = 0.6;
    text.pose.orientation.w = 1.0;
    text.scale.z = 0.12;
    text.color.r = 1.0;
    text.color.g = 1.0;
    text.color.b = 1.0;
    text.color.a = 1.0;
    text.text = "VFH*: goal " + std::to_string(distance_to_goal).substr(0, 4) + " m";
    array.markers.push_back(text);

    marker_pub_->publish(array);
  }

  // 创建箭头 Marker，用于显示目标方向或选中方向。
  // 参数说明：
  // id：Marker 的唯一编号。
  // name：Marker 名称，当前仅保留用于接口可读性。
  // angle：箭头方向角，单位为弧度。
  // length：箭头长度，单位为米。
  // r：箭头颜色红色通道。
  // g：箭头颜色绿色通道。
  // b：箭头颜色蓝色通道。
  // a：箭头透明度通道。
  // label：箭头标签，当前仅保留用于接口可读性。
  visualization_msgs::msg::Marker makeArrowMarker(
    int id,
    const std::string & name,
    double angle,
    double length,
    double r,
    double g,
    double b,
    double a,
    const std::string & label) const
  {
    (void)name;
    (void)label;

    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = "base_link";
    marker.header.stamp = now();
    marker.ns = "vfh_star";
    marker.id = id;
    marker.type = visualization_msgs::msg::Marker::ARROW;
    marker.action = visualization_msgs::msg::Marker::ADD;

    geometry_msgs::msg::Point p0;
    p0.x = 0.0;
    p0.y = 0.0;
    p0.z = 0.15;

    geometry_msgs::msg::Point p1;
    p1.x = length * std::cos(angle);
    p1.y = length * std::sin(angle);
    p1.z = 0.15;

    marker.points.push_back(p0);
    marker.points.push_back(p1);
    marker.scale.x = 0.04;
    marker.scale.y = 0.08;
    marker.scale.z = 0.08;
    marker.color.r = r;
    marker.color.g = g;
    marker.color.b = b;
    marker.color.a = a;
    marker.lifetime = rclcpp::Duration::from_seconds(0.25);
    return marker;
  }

  // 话题与日志路径参数缓存。
  std::string scan_topic_;
  std::string odom_topic_;
  std::string goal_topic_;
  std::string cmd_vel_topic_;
  std::string marker_topic_;
  std::string planned_path_topic_;
  std::string log_directory_;

  // 机器人几何尺寸和激光雷达安装偏移参数。
  double robot_radius_;
  double safety_margin_;
  double laser_x_offset_;
  double laser_y_offset_;

  // VFH* 直方图与候选方向生成参数。
  int sector_count_;
  double histogram_threshold_;
  double histogram_low_threshold_;
  double histogram_high_threshold_;
  int min_valley_width_;
  double influence_distance_;
  double laser_min_range_;
  int max_candidates_per_level_;
  double sector_width_;

  // VFH* 前向搜索和轨迹检查参数。
  int lookahead_depth_;
  double lookahead_step_distance_;
  double lookahead_discount_;
  double max_forward_candidate_angle_;
  double min_progress_step_;
  double trajectory_check_distance_;
  double critical_clearance_margin_;
  double progress_soft_penalty_;
  double histogram_distance_power_;

  // 方向选择总代价中的各项权重参数。
  double weight_target_;
  double weight_smooth_;
  double weight_obstacle_;
  double weight_path_obstacle_;
  double weight_reverse_;
  double weight_turn_;
  double weight_progress_;

  // 控制频率、速度限制、目标容差和前方避障阈值参数。
  double control_frequency_;
  double max_linear_velocity_;
  double min_linear_velocity_;
  double max_angular_velocity_;
  double angular_gain_;
  double goal_align_angular_gain_;
  double heading_slowdown_angle_;
  double goal_tolerance_;
  double goal_angle_tolerance_;
  double slow_down_distance_;
  double avoidance_distance_;
  double avoidance_clearance_;
  double front_slow_distance_;
  double stop_distance_;
  double front_stop_angle_;
  double front_avoidance_angle_;
  double escape_angular_velocity_;

  // 振荡抑制和平滑滤波参数。
  double heading_deadband_;
  double selected_angle_filter_gain_;
  double angular_velocity_filter_gain_;
  double linear_velocity_filter_gain_;
  double direction_switch_penalty_;

  // 功能开关参数。
  bool publish_markers_;
  bool enable_csv_log_;

  // 运行时日志、传感器缓存、状态标志和 ROS 通信对象。
  std::ofstream log_file_;
  double actual_linear_{0.0};
  double actual_angular_{0.0};

  sensor_msgs::msg::LaserScan latest_scan_;
  nav_msgs::msg::Odometry latest_odom_;
  geometry_msgs::msg::PoseStamped latest_goal_;

  bool have_scan_{false};
  bool have_odom_{false};
  bool have_goal_{false};
  bool warned_goal_frame_{false};
  bool goal_reached_reported_{false};

  double last_selected_world_heading_{0.0};
  bool have_last_selected_world_heading_{false};
  std::vector<bool> last_binary_histogram_;
  bool have_last_binary_histogram_{false};
  double last_cmd_linear_x_{0.0};
  double last_cmd_angular_z_{0.0};
  std::vector<geometry_msgs::msg::Point> last_planned_path_;

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr planned_path_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace mower_vfh_star

// 程序入口：初始化 ROS2、启动 VfhStarNode 节点并在退出时关闭 ROS2。
int main(
  int argc,      // argc：命令行参数数量
  char ** argv)  // argv：命令行参数数组
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mower_vfh_star::VfhStarNode>());
  rclcpp::shutdown();
  return 0;
}