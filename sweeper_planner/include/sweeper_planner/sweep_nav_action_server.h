#pragma once

#include <memory>
#include <atomic>
#include <queue>
#include <mutex>
#include <string>
#include <fstream>
#include <filesystem>
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "nav2_costmap_2d/costmap_2d.hpp"
// #include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "nav2_msgs/msg/costmap_update.hpp"
#include "nav2_costmap_2d/costmap_filters/filter_values.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "nav2_msgs/msg/speed_limit.hpp"

#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/u_int16.hpp"

#include "bspline/BSpline.hpp"

#include "astar_planner/astar_planner.hpp"

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>
#include <chrono>

// #include "sweeper_planner/action/start_sweep_nav.hpp"
#include "lebot_sweeper_msgs/action/start_sweep_nav.hpp"

namespace fs = std::filesystem;

using namespace astar_planner;

namespace sweeper_planner
{
/**
 * SweepNav 动作服务器
 * - 接收清扫任务，生成路径并通过 feedback 返回进度
 * - 遵循以下状态机：NORMAL_NAVIGATION / WAITING_AT_OBSTACLE / OBSTACLE_AVOIDANCE
 * - 通过 TF 获取当前机器人位姿，提升索引推进与避障判断的准确性
 */
class SweepNavActionServer : public nav2_util::LifecycleNode
{
public:
  using StartSweepNav = lebot_sweeper_msgs::action::StartSweepNav;
  using GoalHandleStartSweepNav = rclcpp_action::ServerGoalHandle<StartSweepNav>;

  // 构造函数：声明参数、初始化 TF 和动作服务器
  explicit SweepNavActionServer(const rclcpp::NodeOptions & options);
  ~SweepNavActionServer() = default;

  nav2_util::CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  nav2_util::CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  nav2_util::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  nav2_util::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  nav2_util::CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

private:
  // 状态机枚举
  enum FSMState { 
    NORMAL_NAVIGATION = 0, 
    WAITING_AT_OBSTACLE = 1, 
    OBSTACLE_AVOIDANCE = 2, 
    FINISHED = 3,
    FAILED = 4
  };

  // 路径类型枚举
  enum PathType {
    SWEEP_PATH = 0, // 清扫路径
    OBS_PATH = 1,   // 避障路径
    STOP_PATH = 2,   // 停障路径
    GOTO_AREA_PATH = 3 // 前往区域起点路径
  };

  // 路径信息结构体
  struct PathInfo {
    nav_msgs::msg::Path dense_path_;
    size_t cur_index_ = 0;              // 当前路径点索引
    size_t end_index_ = 0;              // 路径的终点索引
    size_t safe_end_index_ = 0;         // 安全终点索引
    bool end_blocked_ = false;          // 终点是否被遮挡
    PathType path_type_{SWEEP_PATH};    // 路径类型

    std::vector<double> cumulative_distances_;   // 累计距离序列
    std::vector<size_t> cur_end_index_vec_;      // 快速查询路径终端索引
    std::vector<double> remain_times_;            // 剩余时间计算
  };

  // 动作服务器
  rclcpp_action::Server<StartSweepNav>::SharedPtr server_;

  // 发布器
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;              // 当前路径
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr dense_path_pub_;        // 全覆盖路径
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr obs_path_pub_;           // 当前绕障路径
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr remain_time_pub_;    // 预估剩余时间
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr cur_area_percent_pub_; // 当前任务百分比
  rclcpp::Publisher<nav2_msgs::msg::SpeedLimit>::SharedPtr speed_limit_pub_;  // 限速
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr task_complete_pub_;      // 任务完成标志
  rclcpp::Publisher<std_msgs::msg::UInt16>::SharedPtr obs_status_pub_;          // 避障状态发布

  // 动态调整参数相关
  double original_xy_goal_tolerance_{0.15};
  double original_yaw_goal_tolerance_{0.2};
  double original_inflation_radius_{0.6335};
  // std_msgs::msg::Float64MultiArray类型的pub
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr param_adjust_pub_;

  // 参数
  std::string global_frame_{"map"};
  std::string base_frame_{"base_link"};
  double expect_distance_{3.0};           // 期望路径长度
  size_t safe_zone_length_{10};           // 安全区间长度，10 * 0.05 = 0.5m
  size_t obstacle_check_length_{30};      // 障碍检查的前瞻路径长度，30 * 0.05 = 1.5m
  unsigned char obs_threshold_{253};        // 障碍阈值
  unsigned char safe_threshold_{200};       // 终点安全阈值
  int extra_obs_path_size_{40};           // 绕障状态下，在绕障路径后额外添加的路径点数量 40 * 0.05 = 2.0m
  size_t stop_distance_{20};              // 在障碍前停止的距离长度，20 * 0.05 = 1.0m
  // double obs_speed_limit_{0.5};           // 绕障状态下的速度限制
  double significant_ratio_{4.0};         // 判断路径相似度的显著比例阈值，路径比例超过2倍或小于0.5倍则认为相似度较低
  double obstacle_wait_time_{10.0};        // 停障等待时间
  double obstacle_timeout_{15.0};          // 绕障超时时间，如果绕障卡住时间超过该值，强制执行绕障路径
  double stuck_normal_timeout_{10.0};     // 正常导航下卡住时，强制向前推进索引的时间阈值
  double severe_stuck_timeout_{30.0};     // 停滞严重超时时间，超过该时间则强制结束任务

  // 运行时标志与上下文
  PathInfo sweep_path_info_; // 当前的清扫路径信息
  PolygonWithHoles2D pwh_;
  std::string cur_task_id_{};
  std::string cur_area_id_{};
  bool continue_flag_{false};   // 是否断点续扫
  bool goto_area_flag_{false};  // 是否是单纯的前往区域起点任务
  bool goto_pose_flag_{false};   // 是否是前往单个目标点的任务
  bool is_charging_point_{false}; // 是否是充电点
  bool start_sweep_flag_{false};   // 是否已经开始清扫
  bool goto_path_success_{false}; // 是否已经成功计算过前往区域起点的路径
  bool finish_flag_{false};     // 任务超时结束标志
  bool reread_flag_{false};     // 是否需要重新读取地图并规划（用于前往区域起点任务的频次控制）
  bool goto_end_blocked_{false};     // 终点被遮挡标志
  FSMState fsm_state_{NORMAL_NAVIGATION};
  geometry_msgs::msg::PoseStamped cur_pose_;
  rclcpp::Time last_stuck_time_;          // 记录上一次停滞的时间
  double stuck_duration_ = 0.0;           // 记录停滞持续时间
  bool is_stuck_ = false;                 // 机器人是否处于停滞状态
  size_t added_index_num_ = 0;            // 额外追加的索引数
  std::deque<PathInfo> path_queue_;       // 路径队列
  rclcpp::Time last_obstacle_time_;       // 记录从其他状态进入停障状态的开始时间
  rclcpp::Time last_index_save_time_;     // 上次保存索引的时间
  rclcpp::Time last_goto_area_time_;      // 上次计算前往区域起点路径的时间
  double index_save_interval_ = 5.0;      // 索引保存的时间间隔
  nav_msgs::msg::Path last_goto_path_;    // 上一次成功计算的前往区域起点的路径
  nav_msgs::msg::Path last_goto_pose_path_;    // 上一次成功计算的前往单个目标点的路径
  double safe_zone_multiplier_{1.0};      // 安全区间的放大倍数
  geometry_msgs::msg::PoseStamped goal_pose_; // 前往单个目标点的位姿
  rclcpp::Time last_compute_coverage_time_; // 记录上一次计算覆盖率的时间，用于频次控制

  // 路径索引记录
  const std::string index_path_ = "./data/index_recorder";
  std::vector<geometry_msgs::msg::PoseStamped> position_history_;

  // TF
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  // 代价地图订阅与管理
  rclcpp::Subscription<nav2_msgs::msg::Costmap>::SharedPtr costmap_raw_sub_;
  rclcpp::Subscription<nav2_msgs::msg::CostmapUpdate>::SharedPtr costmap_update_sub_;
  std::unique_ptr<nav2_costmap_2d::Costmap2D> costmap_; // 手动管理代价地图
  std::mutex costmap_mutex_; // 线程锁：订阅回调+主线程并发访问
  std::unique_ptr<astar_planner::AStarPlanner> astar_planner_;

  // ==================== 动作回调函数 ====================
  rclcpp_action::GoalResponse handle_goal(const rclcpp_action::GoalUUID &,
                                          std::shared_ptr<const StartSweepNav::Goal> goal);
  rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandleStartSweepNav>);
  void handle_accepted(const std::shared_ptr<GoalHandleStartSweepNav> goal_handle);

  // 寻找目标点附近的安全终点
  bool findSafeGoalNearTarget(const geometry_msgs::msg::PoseStamped& target, geometry_msgs::msg::PoseStamped& safe_goal) {
    safe_goal.header = target.header;
    safe_goal.pose.orientation = target.pose.orientation; // 保持方向不变
    
    const double search_radius = 2.5; // 搜索半径，单位：米
    const double step = 0.5;  // 搜索步长，单位：米
    const double angles[] = {0, M_PI/4, M_PI/2, 3*M_PI/4, M_PI, 5*M_PI/4, 3*M_PI/2, 7*M_PI/4}; // 搜索角度，单位：弧度
    
    // 从近到远搜索
    for (double r = step; r <= search_radius; r += step) {
      // 从不同角度搜索
      for (double angle : angles) {
        double x = target.pose.position.x + r * cos(angle);
        double y = target.pose.position.y + r * sin(angle);
        
        // 检查该位置是否安全
        if (get_cost(x, y) == 0) {
          safe_goal.pose.position.x = x;
          safe_goal.pose.position.y = y;
          return true;
        }
      }
    }
    
    // 未找到安全终点，返回false
    return false;
  }

  bool findSafeGoalAlongRay(
      const geometry_msgs::msg::PoseStamped& target,
      geometry_msgs::msg::PoseStamped& safe_goal)
  {
      // ========== 可调参数（根据机器人尺寸修改）==========
      static constexpr double SAFE_LENGTH = 0.2;    // 所需连续安全区间长度
      static constexpr double CHECK_STEP = 0.05;    // 检测步长（越大越快，精度越低）
      static constexpr double MAX_BACK_DIST = 3.0;  // 最大回退搜索距离
      static constexpr double MIN_OFFSET = 0.05;     // 跳过目标点本身的最小距离

      // 初始化输出位姿
      safe_goal.header = target.header;
      safe_goal.pose.orientation = target.pose.orientation;

      // 1. 预计算射线方向（仅计算1次）
      const double dx = cur_pose_.pose.position.x - target.pose.position.x;
      const double dy = cur_pose_.pose.position.y - target.pose.position.y;
      const double total_dist = std::hypot(dx, dy);

      // 边界：目标点就是当前点，直接返回
      if (total_dist < 0.01) {
          safe_goal.pose.position = target.pose.position;
          return true;
      }

      // 单位方向向量（目标点 → 机器人方向）
      const double dir_x = dx / total_dist;
      const double dir_y = dy / total_dist;

      // 2. 预计算搜索边界（仅计算1次，避免循环内重复运算）
      const double max_search = std::min(total_dist, MAX_BACK_DIST);
      const int start_step = std::ceil(MIN_OFFSET / CHECK_STEP);
      const int max_step = std::floor(max_search / CHECK_STEP);

      // 3. 核心：单次遍历射线，实时统计连续安全长度（最高效）
      double continuous_safe = 0.0;
      for (int i = start_step; i <= max_step; ++i)
      {
        // 当前检测点坐标
        const double dist = i * CHECK_STEP;
        const double x = target.pose.position.x + dist * dir_x;
        const double y = target.pose.position.y + dist * dir_y;

        if (get_cost(x, y) == 0) {
            continuous_safe += CHECK_STEP;
            // 满足安全长度 → 立即计算中点并返回（提前终止，极致高效）
            if (continuous_safe >= SAFE_LENGTH) {
                const double mid_dist = dist - SAFE_LENGTH / 2.0;
                safe_goal.pose.position.x = target.pose.position.x + mid_dist * dir_x;
                safe_goal.pose.position.y = target.pose.position.y + mid_dist * dir_y;
                std::cout << "找到安全终点，距离目标点: " << mid_dist << " 米" << std::endl;
                return true;
            }
        } else {
            // 遇到障碍物，连续安全段清零，重置计数
            continuous_safe = 0.0;
        }
      }

      // 未找到符合要求的安全区间，尝试附近搜索
      if(findSafeGoalNearTarget(target, safe_goal)){
        RCLCPP_INFO(get_logger(), "沿射线未找到安全终点，改为附近搜索，成功找到安全终点");
        return true;
      } else {
        RCLCPP_WARN(get_logger(), "沿射线未找到安全终点，且附近搜索也未找到安全终点");
        return false;
      }
  }

  void costmapRawCallback(const nav2_msgs::msg::Costmap::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(costmap_mutex_);
    
    bool update_flag = false;

    // 1. 检查是否需要重建地图（尺寸、分辨率、原点任一变化都重建）
    if (!costmap_) {
      // 第一次初始化
      costmap_ = std::make_unique<nav2_costmap_2d::Costmap2D>(
        msg->metadata.size_x,
        msg->metadata.size_y,
        msg->metadata.resolution,
        msg->metadata.origin.position.x,
        msg->metadata.origin.position.y
      );
      update_flag = true;
    } else {
      bool size_changed = 
        (costmap_->getSizeInCellsX() != msg->metadata.size_x) ||
        (costmap_->getSizeInCellsY() != msg->metadata.size_y);
      bool resolution_changed = 
        fabs(costmap_->getResolution() - msg->metadata.resolution) >= 1e-6;
      bool origin_changed = 
        fabs(costmap_->getOriginX() - msg->metadata.origin.position.x) >= 1e-6 ||
        fabs(costmap_->getOriginY() - msg->metadata.origin.position.y) >= 1e-6;

      if (size_changed || resolution_changed || origin_changed) {
        // 重建地图
        costmap_ = std::make_unique<nav2_costmap_2d::Costmap2D>(
          msg->metadata.size_x,
          msg->metadata.size_y,
          msg->metadata.resolution,
          msg->metadata.origin.position.x,
          msg->metadata.origin.position.y
        );
        update_flag = true;
      }
    }

    // 2. 无论是否重建，只要有数据就更新
    if (!msg->data.empty()) {
      std::memcpy(costmap_->getCharMap(), msg->data.data(), msg->data.size());
    }

    // 3. 仅当地图重建时更新 A* 规划器
    if (update_flag) {
      if (astar_planner_) {
        astar_planner_->setCostmap(costmap_.get());
        astar_planner_->resetGrid();
      }
      RCLCPP_INFO(get_logger(), "全局代价地图重建成功：[%u x %u], 分辨率%.2f", 
        msg->metadata.size_x, msg->metadata.size_y, msg->metadata.resolution);
    } else {
      RCLCPP_DEBUG(get_logger(), "全局代价地图数据更新成功");
    }
  }

  void costmapUpdateCallback(const nav2_msgs::msg::CostmapUpdate::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(costmap_mutex_);
    
    // 1. 确保代价地图已初始化
    if (!costmap_) {
      RCLCPP_WARN(get_logger(), "代价地图未初始化，忽略局部更新");
      return;
    }

    // 2. 检查更新区域是否在地图范围内
    if (msg->x >= costmap_->getSizeInCellsX() || 
        msg->y >= costmap_->getSizeInCellsY() ||
        msg->x + msg->size_x > costmap_->getSizeInCellsX() ||
        msg->y + msg->size_y > costmap_->getSizeInCellsY()) {
      RCLCPP_WARN(get_logger(), "局部更新区域超出地图范围，忽略更新");
      return;
    }

    // 3. 检查数据大小是否匹配
    if (msg->data.empty() || msg->data.size() != msg->size_x * msg->size_y) {
      RCLCPP_WARN(get_logger(), "局部更新数据为空或大小不匹配，忽略更新");
      return;
    }

    // 4. 逐行拷贝数据
    unsigned char* map_data = costmap_->getCharMap();
    int map_width = costmap_->getSizeInCellsX();
    
    for (uint32_t y = 0; y < msg->size_y; y++) {
      // 计算目标行和源行的起始索引
      int target_idx = (msg->y + y) * map_width + msg->x;
      int source_idx = y * msg->size_x;
      // 直接拷贝一行数据
      std::memcpy(map_data + target_idx, msg->data.data() + source_idx, msg->size_x);
    }
    
    RCLCPP_DEBUG(get_logger(), "全局代价地图局部更新成功：位置(%u, %u)，大小[%u x %u]", 
      msg->x, msg->y, msg->size_x, msg->size_y);
  }

  // ==================== 辅助函数 ====================
  // 判断raw_path的终点是否比起点更近，如果是则反转路径
  void reversePathIfNeeded(nav_msgs::msg::Path & raw_path){
    if(raw_path.poses.empty()) return;

    const auto& start = raw_path.poses.front();
    const auto& end = raw_path.poses.back();

    double dist_to_start = std::hypot(cur_pose_.pose.position.x - start.pose.position.x,
                                      cur_pose_.pose.position.y - start.pose.position.y);
    double dist_to_end = std::hypot(cur_pose_.pose.position.x - end.pose.position.x,
                                    cur_pose_.pose.position.y - end.pose.position.y);

    if (dist_to_end < dist_to_start) {
      std::reverse(raw_path.poses.begin(), raw_path.poses.end());
      RCLCPP_INFO(get_logger(), "反转路径以适应当前位姿");
    }
  }

  void clearSweepTaskHistory(){
    // 清空可能存在的路径
    while (!path_queue_.empty()) {path_queue_.pop_front();}
    // 清空 ID
    cur_task_id_.clear();
    cur_area_id_.clear();
    position_history_.clear();
    last_goto_path_.poses.clear();
    last_goto_pose_path_.poses.clear();
    finish_flag_ = false;
  }

  void adjustMultiplier(double distance_to_path){
    if(distance_to_path < 0.2){
      safe_zone_multiplier_ = 1.0; }
    else if(distance_to_path < 1.2){
      safe_zone_multiplier_ = distance_to_path + 0.8; }
    else {
      safe_zone_multiplier_ = 2.0;} // 最大放大倍数
  }

  void pubObsStatus(){
    std_msgs::msg::UInt16 msg;
    msg.data = 6; // 避障状态
    obs_status_pub_->publish(msg);
  }

  void setGoalTolerances(double xy_tol, double yaw_tol);

  // 应用前往区域起点的参数调整
  void applyGotoAreaParams();

  // 应用清扫的参数调整
  void applyStartSweepParams();

  // 恢复原始参数值
  void resetParamsToOriginal();

  // 反馈PLN错误信息
  void process_error_code(const AStarStatus& status, std::shared_ptr<StartSweepNav::Result>& result);

  // 检查路径中是否存在大于253的点
  bool isPathBlocked(const nav_msgs::msg::Path & path);

  // 判断两点连线的路径是否存在障碍
  bool isLineBlocked(const geometry_msgs::msg::PoseStamped & p1, const geometry_msgs::msg::PoseStamped & p2);

  // 裁剪路径，计算path离cur_pose_距离最近的点,并从该点开始生成新的路径
  nav_msgs::msg::Path cutPathToCurrentPose(const nav_msgs::msg::Path & path);

  // 获取位姿处的代价
  unsigned char get_cost(const geometry_msgs::msg::Pose & pose);
  unsigned char get_cost(const double& x, const double& y);

  // 从TF更新当前位姿
  bool updateCurrentPoseFromTF();

  // ==================== 核心执行函数 ====================
  // 主执行函数：运行状态机并发布反馈与结果
  void execute(const std::shared_ptr<GoalHandleStartSweepNav> goal_handle);

  // 状态机执行函数
  void executeFSM(nav_msgs::msg::Path & plan, std::shared_ptr<StartSweepNav::Result> result);

  // ==================== FSM状态处理函数 ====================
  // 正常导航状态处理
  void handleNormalNavigation(PathInfo & path_info, nav_msgs::msg::Path & plan, std::shared_ptr<StartSweepNav::Result>& result);

  // 等待障碍物状态处理
  void handleWaitingAtObstacle(PathInfo & path_info, nav_msgs::msg::Path & plan, std::shared_ptr<StartSweepNav::Result>& result);

  // 避障状态处理
  void handleObstacleAvoidance(PathInfo & path_info, nav_msgs::msg::Path & plan, std::shared_ptr<StartSweepNav::Result>& result);

  // ==================== 路径处理辅助函数 ====================
  // 检查从 start_idx 到 end_idx 的路径是否存在障碍，并记录障碍索引 obstacle_idx
  bool checkObstacleInPath(const PathInfo & path_info, 
    const size_t start_idx, const size_t end_idx, size_t & obstacle_idx, const size_t check_length);

  // 生成停障路径
  void generateStopPath(const PathInfo & path_info, const size_t obstacle_idx, nav_msgs::msg::Path & plan);

  // 生成正常导航路径
  void generateNormalPath(const PathInfo & path_info, nav_msgs::msg::Path & plan);

  // 寻找安全区间
  bool findSafeIndex(const nav_msgs::msg::Path& path, const size_t start_index, size_t& safe_index_start,
    size_t& safe_index_end, const unsigned char cost_threshold, size_t min_length);

  // ==================== 路径生成与处理函数 ====================
  // 预计算累计距离
  std::vector<double> precomputeCumulativeDistances(const nav_msgs::msg::Path& path);
  std::vector<double> precomputeCumulativeDistances(const nav_msgs::msg::Path& dense_path, const std::vector<double>& curvatures);

  // 预计算终端索引
  std::vector<size_t> precomputeEndIndices(const nav_msgs::msg::Path& path,
    const std::vector<double>& cumulative_distances, double expect_distance);

  // 清理路径中过近的点
  nav_msgs::msg::Path cleanPath(const nav_msgs::msg::Path& path, const double& distance_threshold);

  // 找到最近的路径点
  size_t findNearestWaypoint(const nav_msgs::msg::Path& path, const size_t start_index,
    const geometry_msgs::msg::PoseStamped & current_pose, const size_t max_interval = 15);

  // 从YAML文件读取路径信息到path
  bool readPathFromYaml(const std::string& file_path, nav_msgs::msg::Path& path, PolygonWithHoles2D& pwh);

  // 将一组离散点转换为路径(同时计算方向角)
  bool pointsToPath(const std::vector<Point2D> & points, nav_msgs::msg::Path & path,
    const std::string& frame_id = "map");

  // 计算两点间距离（米）
  double distanceBetweenPoses(const geometry_msgs::msg::PoseStamped & p1,
    const geometry_msgs::msg::PoseStamped & p2);

  double distanceSquaredBetweenPoses(const geometry_msgs::msg::PoseStamped & p1,
    const geometry_msgs::msg::PoseStamped & p2);

  // 预估剩余时间序列计算
  bool calRemainTime(const nav_msgs::msg::Path& path, const std::vector<double>& curvatures,
    const double max_speed, const double min_speed, std::vector<double>& remain_times);

  // 根据两点确定方向并转换为四元数
  void setOrientationFromPoints(const Point2D& p1, const Point2D& p2,
    geometry_msgs::msg::Quaternion& quat);

  // 保存索引到YAML文件
  bool saveIndexToYaml(const std::string& file_path, const size_t& cur_index);

  // 从YAML文件读取索引
  bool readIndexFromYaml(const std::string& file_path, size_t& cur_index);

  // 计算路径相似度,true表示相似度较高，false表示相似度较低
  bool calculatePathSimilarity(const nav_msgs::msg::Path& obstacle_path,
                                const nav_msgs::msg::Path& original_path,
                                size_t start_index,
                                size_t end_index);
  bool calculatePathSimilarity(const nav_msgs::msg::Path& obstacle_path,
                                size_t start_index,
                                size_t end_index);
  // // 发布速度限制函数
  // void publishSpeedLimit(const double max_speed){
  //   nav2_msgs::msg::SpeedLimit speed_limit_msg;
  //   speed_limit_msg.header.stamp = this->now();
  //   speed_limit_msg.header.frame_id = global_frame_;
  //   if(max_speed > 0.01){
  //     RCLCPP_INFO(get_logger(), "Published speed limit: %.2f m/s", max_speed);
  //     speed_limit_msg.speed_limit = max_speed;
  //   } else {
  //     RCLCPP_INFO(get_logger(), "Published speed limit: No limit");
  //     speed_limit_msg.speed_limit = nav2_costmap_2d::NO_SPEED_LIMIT;
  //   }
  //   speed_limit_msg.percentage = false;
  //   speed_limit_pub_->publish(speed_limit_msg);
  // }

  // 发布任务完成函数
  void publishTaskComplete(){
    std_msgs::msg::Bool task_complete_msg;
    task_complete_msg.data = true;
    task_complete_pub_->publish(task_complete_msg);
  }

  double computeCoverageRate(std::vector<geometry_msgs::msg::PoseStamped>& all_poses, bool save_image = false){
    if (all_poses.size() < 2) return 0.0;
    if (pwh_.outer.vertices.empty()) return 0.0;

    // 1. 计算区域边界
    double minx = pwh_.outer.vertices.front().x;
    double maxx = pwh_.outer.vertices.front().x;
    double miny = pwh_.outer.vertices.front().y;
    double maxy = pwh_.outer.vertices.front().y;
    for (const auto& v : pwh_.outer.vertices) {
      minx = std::min(minx, v.x);
      maxx = std::max(maxx, v.x);
      miny = std::min(miny, v.y);
      maxy = std::max(maxy, v.y);
    }

    // 边距 + 缩放比例
    const double margin = 0.5;
    minx -= margin; maxx += margin;
    miny -= margin; maxy += margin;
    const double scale = 50.0;
    const int width = std::max(1, static_cast<int>((maxx - minx) * scale));
    const int height = std::max(1, static_cast<int>((maxy - miny) * scale));

    // 世界坐标转图像坐标
    auto worldToImg = [&](double wx, double wy)->cv::Point{
      int ix = static_cast<int>((wx - minx) * scale);
      int iy = static_cast<int>((maxy - wy) * scale);
      return cv::Point(ix, iy);
    };

    // 2. 创建掩膜 + 绘制工作区域（外轮廓填充白色）
    cv::Mat mask(height, width, CV_8UC1, cv::Scalar(0));
    std::vector<cv::Point> outer_pts;
    outer_pts.reserve(pwh_.outer.vertices.size());
    for(const auto& v : pwh_.outer.vertices){
      outer_pts.push_back(worldToImg(v.x, v.y));
    }
    if(!outer_pts.empty()){
      const std::vector<std::vector<cv::Point>> polys{outer_pts};
      cv::fillPoly(mask, polys, cv::Scalar(255));
    }

    // 3. 挖除孔洞（填充黑色）
    for(const auto& hole : pwh_.holes){
      std::vector<cv::Point> hole_pts;
      hole_pts.reserve(hole.vertices.size());
      for(const auto& v : hole.vertices){
        hole_pts.push_back(worldToImg(v.x, v.y));
      }
      if(!hole_pts.empty()){
        const std::vector<std::vector<cv::Point>> hpolys{hole_pts};
        cv::fillPoly(mask, hpolys, cv::Scalar(0));
      }
    }

    // 总有效区域像素
    const int white_total = cv::countNonZero(mask);
    if (white_total == 0) return 0.0;

    // 4. 绘制机器人覆盖路径（覆盖区域设为黑色）
    std::vector<cv::Point> path_pts;
    path_pts.reserve(all_poses.size());
    for(const auto& pose : all_poses){
      path_pts.push_back(worldToImg(pose.pose.position.x, pose.pose.position.y));
    }
    if(path_pts.size() >= 2){
      int thickness = std::max(1, static_cast<int>(0.6 * scale));
      cv::polylines(mask, path_pts, false, cv::Scalar(0), thickness, cv::LINE_AA);
    }

    // ====================== 新增代码：保存覆盖率可视化结果 ======================
    if(save_image){
      // 1. 自动创建 ./data/ 目录（不存在则创建，存在则跳过）
      fs::create_directories("./data/my_path_recorder");
      // 2. 定义保存路径
      const std::string save_image_path = "./data/my_path_recorder/coverage_visual.png";
      // 3. 保存OpenCV图像
      bool save_flag = cv::imwrite(save_image_path, mask);
      // 4. ROS2日志输出保存结果（可根据需求删除）
      if (save_flag) {
        RCLCPP_INFO(rclcpp::get_logger("coverage_calc"), "覆盖率图像保存成功！路径：%s", save_image_path.c_str());
      } else {
        RCLCPP_ERROR(rclcpp::get_logger("coverage_calc"), "覆盖率图像保存失败！");
      }
    }
    // ==========================================================================

    // 计算剩余未覆盖像素 + 覆盖率
    const int white_remain = cv::countNonZero(mask);
    double coverage = static_cast<double>(white_total - white_remain) / static_cast<double>(white_total);
    coverage = std::clamp(coverage, 0.0, 1.0);
    return coverage;
  }

  // // 计算覆盖率
  // double computeCoverageRate(std::vector<geometry_msgs::msg::PoseStamped>& all_poses){
  //   if (all_poses.size() < 2) return 0.0;
  //   if (pwh_.outer.vertices.empty()) return 0.0;
  //   double minx = pwh_.outer.vertices.front().x;
  //   double maxx = pwh_.outer.vertices.front().x;
  //   double miny = pwh_.outer.vertices.front().y;
  //   double maxy = pwh_.outer.vertices.front().y;
  //   for (const auto& v : pwh_.outer.vertices) {
  //     minx = std::min(minx, v.x);
  //     maxx = std::max(maxx, v.x);
  //     miny = std::min(miny, v.y);
  //     maxy = std::max(maxy, v.y);
  //   }
  //   const double margin = 0.5;
  //   minx -= margin; maxx += margin;
  //   miny -= margin; maxy += margin;
  //   const double scale = 50.0;
  //   const int width = std::max(1, static_cast<int>((maxx - minx) * scale));
  //   const int height = std::max(1, static_cast<int>((maxy - miny) * scale));
  //   auto worldToImg = [&](double wx, double wy)->cv::Point{
  //     int ix = static_cast<int>((wx - minx) * scale);
  //     int iy = static_cast<int>((maxy - wy) * scale);
  //     return cv::Point(ix, iy);
  //   };
  //   cv::Mat mask(height, width, CV_8UC1, cv::Scalar(0));
  //   std::vector<cv::Point> outer_pts;
  //   outer_pts.reserve(pwh_.outer.vertices.size());
  //   for(const auto& v : pwh_.outer.vertices){
  //     outer_pts.push_back(worldToImg(v.x, v.y));
  //   }
  //   if(!outer_pts.empty()){
  //     const std::vector<std::vector<cv::Point>> polys{outer_pts};
  //     cv::fillPoly(mask, polys, cv::Scalar(255));
  //   }
  //   for(const auto& hole : pwh_.holes){
  //     std::vector<cv::Point> hole_pts;
  //     hole_pts.reserve(hole.vertices.size());
  //     for(const auto& v : hole.vertices){
  //       hole_pts.push_back(worldToImg(v.x, v.y));
  //     }
  //     if(!hole_pts.empty()){
  //       const std::vector<std::vector<cv::Point>> hpolys{hole_pts};
  //       cv::fillPoly(mask, hpolys, cv::Scalar(0));
  //     }
  //   }
  //   const int white_total = cv::countNonZero(mask);
  //   if (white_total == 0) return 0.0;
  //   std::vector<cv::Point> path_pts;
  //   path_pts.reserve(all_poses.size());
  //   for(const auto& pose : all_poses){
  //     path_pts.push_back(worldToImg(pose.pose.position.x, pose.pose.position.y));
  //   }
  //   if(path_pts.size() >= 2){
  //     int thickness = std::max(1, static_cast<int>(0.7 * scale));
  //     cv::polylines(mask, path_pts, false, cv::Scalar(0), thickness, cv::LINE_AA);
  //   }
  //   const int white_remain = cv::countNonZero(mask);
  //   double coverage = static_cast<double>(white_total - white_remain) / static_cast<double>(white_total);
  //   coverage = std::clamp(coverage, 0.0, 1.0);
  //   return coverage;
  // }
};

}  // namespace sweeper_planner