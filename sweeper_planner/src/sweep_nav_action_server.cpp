#include "sweeper_planner/sweep_nav_action_server.h"

#include <thread>
#include <fstream>
#include <limits>
#include <yaml-cpp/yaml.h>

#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace sweeper_planner {

// ==================== 构造与生命周期函数 ====================

SweepNavActionServer::SweepNavActionServer(const rclcpp::NodeOptions& options)
    : nav2_util::LifecycleNode("sweep_nav_action_server", "", options) {
  // 1. 初始化独立TF缓冲+监听器
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  // 2. 订阅代价地图原始话题
  costmap_raw_sub_ = this->create_subscription<nav2_msgs::msg::Costmap>(
    "/global_costmap/costmap_raw",
    rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
    std::bind(&SweepNavActionServer::costmapRawCallback, this, std::placeholders::_1)
  );

  // 订阅代价地图更新（用于局部更新）
  costmap_update_sub_ = this->create_subscription<nav2_msgs::msg::CostmapUpdate>(
    "/global_costmap/costmap_raw_updates",
    rclcpp::QoS(rclcpp::KeepLast(10)).reliable(),
    std::bind(&SweepNavActionServer::costmapUpdateCallback, this, std::placeholders::_1)
  );

  // 初始化空代价地图
  costmap_ = nullptr;
}

nav2_util::CallbackReturn SweepNavActionServer::on_configure(const rclcpp_lifecycle::State&) {
  server_ = rclcpp_action::create_server<StartSweepNav>(
      shared_from_this(), "start_sweep_nav",
      std::bind(&SweepNavActionServer::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&SweepNavActionServer::handle_cancel, this, std::placeholders::_1),
      std::bind(&SweepNavActionServer::handle_accepted, this, std::placeholders::_1));

  path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/ccpp_path", 10);
  dense_path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/ccpp_full_path", 10);
  obs_path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/ccpp_obs_path", 10);
  remain_time_pub_ = this->create_publisher<std_msgs::msg::Float64>("/ccpp_remain_time", 1);
  cur_area_percent_pub_ = this->create_publisher<std_msgs::msg::Float64>("/cur_area_percent", 1);
  speed_limit_pub_ = this->create_publisher<nav2_msgs::msg::SpeedLimit>("/speed_limit", 10);
  task_complete_pub_ = this->create_publisher<std_msgs::msg::Bool>("/task_complete", 1);
  obs_status_pub_ = this->create_publisher<std_msgs::msg::UInt16>("/host_status", 10);
                                                               
  astar_planner_ = std::make_unique<astar_planner::AStarPlanner>();
  fsm_state_ = NORMAL_NAVIGATION;

  // 尝试在 /data目录下创建 index_recorder 文件夹
  if (!std::filesystem::exists(index_path_)) {
    std::filesystem::create_directory(index_path_);
  }

  param_adjust_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>("/goal_tolerance_update", 10);

  std::cout << "SweepNavActionServer 配置成功 !!!" << std::endl;
  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn SweepNavActionServer::on_activate(const rclcpp_lifecycle::State&) {
  // 等待代价地图第一次更新（可选，防止空指针）
  rclcpp::Rate rate(10);
  int wait_cnt = 0;
  while (!costmap_ && wait_cnt < 100) { // 最多等待10秒
    rate.sleep();
    wait_cnt++;
  }

  if (astar_planner_ && costmap_) {
    astar_planner_->initialize(costmap_.get(), false, 254);
  } else {
    RCLCPP_ERROR(get_logger(), "代价地图初始化失败，A*规划器无法启动！");
  }
  last_index_save_time_ = this->now(); 
  last_goto_area_time_ = this->now();
  last_compute_coverage_time_ = this->now();

  createBond();
  std::cout << "SweepNavActionServer actived !!!" << std::endl;
  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn SweepNavActionServer::on_deactivate(const rclcpp_lifecycle::State&) {
  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn SweepNavActionServer::on_cleanup(const rclcpp_lifecycle::State&) {

  server_.reset();
  tf_buffer_.reset();
  tf_listener_.reset();
  costmap_raw_sub_.reset();
  costmap_update_sub_.reset();
  costmap_.reset();
  astar_planner_.reset();
  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn SweepNavActionServer::on_shutdown(const rclcpp_lifecycle::State&) {
  return nav2_util::CallbackReturn::SUCCESS;
}

// ==================== 动作回调函数 ====================

rclcpp_action::GoalResponse SweepNavActionServer::handle_goal(
    const rclcpp_action::GoalUUID&,
    std::shared_ptr<const StartSweepNav::Goal> goal) {
      
  goto_pose_flag_ = goal->goto_pose_flag;
  is_charging_point_ = goal->goto_charge_flag;
  if(goto_pose_flag_){
    std::cout << "前往单个目标点的任务" << std::endl;
    goto_pose_flag_ = true;
    if(goal->goal_pose != goal_pose_){
      std::cout << "目标点发生变化" << std::endl;
      // 清空历史路径
      last_goto_pose_path_.poses.clear();
      goto_end_blocked_ = false;
    }
    goal_pose_ = goal->goal_pose;
    astar_planner_->setEdgeFlag(false); // 设置为非贴边模式
    // 清理数据
    goto_area_flag_ = false;
    start_sweep_flag_ = false;
    cur_task_id_.clear();
    cur_area_id_.clear();
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  } else {
    last_goto_pose_path_.poses.clear();
    goto_end_blocked_ = false;
  }

  continue_flag_ = goal->continue_flag;

  if(goal->goto_area_flag){
    if((this->now() - last_goto_area_time_).seconds() > 5.0){ // goto_area过程中可能修改了区域属性
      reread_flag_ = true; 
    } else {
      reread_flag_ = false;
    }
    last_goto_area_time_ = this->now();
  } else {
    reread_flag_ = false;
  }

  // 1.检查 ID 是否变化 、 或者是从非前往区域起点任务切换到前往区域起点任务、或者是需要重新读取地图并规划（前往区域起点任务的频次控制），满足任一条件则认为任务切换了，需要重新加载路径
  if ((cur_task_id_ != goal->task_id || cur_area_id_ != goal->area_id) || 
      (goal->goto_area_flag == true && goto_area_flag_ == false) || reread_flag_) {
    std::cout << "切换了任务，全部重置" << std::endl;
    cur_task_id_ = goal->task_id;
    cur_area_id_ = goal->area_id;
    while (!path_queue_.empty()) { path_queue_.pop_front(); }

    PathInfo path_info;
    nav_msgs::msg::Path raw_path;
    std::string path_file = "./data/my_path_recorder/" + cur_area_id_ + ".yaml";
    if (!readPathFromYaml(path_file, raw_path, pwh_)) {
      RCLCPP_ERROR(get_logger(), "Failed to read path from YAML: %s", path_file.c_str());
      return rclcpp_action::GoalResponse::REJECT;
    }
    // 判断raw_path的终点是否比起点更近，如果是则反转路径
    reversePathIfNeeded(raw_path);

    std::vector<Point2D> curvePoints;
    std::vector<double> curvatures;
    Polygon2D pathVertices;
    pathVertices.vertices.reserve(raw_path.poses.size());
    for (auto& pose : raw_path.poses) {
      pathVertices.vertices.emplace_back(pose.pose.position.x, pose.pose.position.y);
    }

    if (bspline_optimizer::generateBSplineCurvefromPath(pathVertices, curvePoints, curvatures)) {
      path_info.dense_path_.poses.clear();
      pointsToPath(curvePoints, path_info.dense_path_);
      RCLCPP_INFO(get_logger(), "当前总的路径点索引个数： %ld", curvePoints.size());
    }

    path_info.end_index_ = path_info.dense_path_.poses.size() - 1;
    path_info.safe_end_index_ = path_info.dense_path_.poses.size() - 1;
    path_info.cumulative_distances_ = precomputeCumulativeDistances(path_info.dense_path_, curvatures);
    path_info.cur_end_index_vec_ = precomputeEndIndices(path_info.dense_path_, path_info.cumulative_distances_, expect_distance_);

    if (calRemainTime(path_info.dense_path_, curvatures, 0.7, 0.1, path_info.remain_times_)) {
      RCLCPP_INFO(get_logger(), "预估剩余时间序列计算成功");
    }

    // 3. 检查是否是断点续扫
    if (continue_flag_) {
      std::string index_file = index_path_ + "/" + cur_task_id_ + "_" + cur_area_id_ + ".yaml";
      if (readIndexFromYaml(index_file, path_info.cur_index_)) {
        std::cout << "切换了任务，成功读取索引: " << path_info.cur_index_ << std::endl;
      } else {
        std::cout << "切换了任务，从文件读取索引失败, starting from 0" << std::endl;
        path_info.cur_index_ = 0;
      }
    }

    // path_queue_.push_back(path_info);
    sweep_path_info_ = path_info;
    
    // 清空中间变量
    std::cout << "清空中间变量" << std::endl;
    stuck_duration_ = 0.0;
    is_stuck_ = false;
    added_index_num_ = 0;
    position_history_.clear();
    last_goto_path_.poses.clear();
  }

  // 2.检查是否是单纯的前往区域起点任务
  if (goal->goto_area_flag) {
    astar_planner_->setEdgeFlag(false); // 设置为非贴边模式
    // 若之前不是goto任务，则需要读取索引起点
    if(goto_area_flag_ == false){
      // 判断是否需要断点续扫
      if (continue_flag_) {
        std::string index_file = index_path_ + "/" + cur_task_id_ + "_" + cur_area_id_ + ".yaml";
        if (readIndexFromYaml(index_file, sweep_path_info_.cur_index_)) {
          std::cout << "没切换任务，成功读取索引: " << sweep_path_info_.cur_index_ << std::endl;
        } else {
          std::cout << "没切换任务，从文件读取索引失败, starting from 0" << std::endl;
          sweep_path_info_.cur_index_ = 0;
        }
      } else {
        sweep_path_info_.cur_index_ = 0;
        std::cout << "不是断点续扫，从头开始" << std::endl;
      }
    }
    std::cout << "单纯的前往区域起点任务" << std::endl;
    goto_area_flag_ = true;
    start_sweep_flag_ = false;
    is_stuck_ = false;
  } else if(start_sweep_flag_ == false) { // 3.正常的清扫任务，且尚未开始清扫
    astar_planner_->setEdgeFlag(true); // 设置为贴边模式
    // 将清扫路径加入队列
    std::cout << "开启正常的清扫任务" << std::endl;
    while (!path_queue_.empty()) { path_queue_.pop_front(); }
    path_queue_.push_back(sweep_path_info_);
    goto_area_flag_ = false;
    start_sweep_flag_ = true;
    is_stuck_ = false;
    finish_flag_ = false;
    last_goto_path_.poses.clear();
    // 应用清扫的参数调整
    applyStartSweepParams();
  }

  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse SweepNavActionServer::handle_cancel(
    const std::shared_ptr<GoalHandleStartSweepNav>) {
  std::cout << "收到取消请求" << std::endl;
  return rclcpp_action::CancelResponse::ACCEPT;
}

void SweepNavActionServer::handle_accepted(
    const std::shared_ptr<GoalHandleStartSweepNav> goal_handle) {
  // std::cout << "SweepNavActionServer handle_accepted()" << std::endl;
  std::thread([this, goal_handle]() { this->execute(goal_handle); }).detach();
}

// ==================== 核心执行函数 ====================

void SweepNavActionServer::execute(const std::shared_ptr<GoalHandleStartSweepNav> goal_handle) {
  // 计时
  auto start_time = this->now();

  nav_msgs::msg::Path plan;
  plan.header.frame_id = global_frame_;

  // 更新当前位姿
  updateCurrentPoseFromTF();

  // 0. 检查是否是前往单个目标点的任务
  if(goto_pose_flag_){
    // 0.1. 检查上一次路径是否可用
    if(!last_goto_pose_path_.poses.empty()){
      last_goto_pose_path_ = cutPathToCurrentPose(last_goto_pose_path_); // 裁剪路径，去掉已经经过的部分
      if(isPathBlocked(last_goto_pose_path_)){
        std::cout << "last_goto_pose_path_存在障碍物，不能直接使用，重新规划" << std::endl;
      } else {
        std::cout << "last_goto_pose_path_可用，直接使用" << std::endl;
        auto result = std::make_shared<StartSweepNav::Result>();
        if(last_goto_pose_path_.poses.size() <= 4){
          if(goto_end_blocked_ && is_charging_point_){
            result->fsm_state = FAILED; // 之前终点被遮挡且是充电点任务，认为失败，因为安全点不是真正的目标点
            process_error_code(AStarStatus::ERROR_GOAL_INVALID, result);
            std::cout << "之前终点被遮挡且是充电点任务，返回失败" << std::endl;
          } else {
            result->fsm_state = FINISHED; // 否则认为完成，因为路径已经非常短了
            std::cout << "裁剪后路径长度不足4个点，直接返回完成状态" << std::endl;
            std::cout << "goto_end_blocked_: " << goto_end_blocked_ << ", is_charging_point_: " << is_charging_point_ << std::endl;
          }
        } else {
          result->fsm_state = NORMAL_NAVIGATION;
        }
        result->path = last_goto_pose_path_;
        goal_handle->succeed(result);
        path_pub_->publish(last_goto_pose_path_);
        auto end_time = this->now();
        std::cout << "sweeper_planner 耗时: " << (end_time - start_time).seconds() << "秒" << std::endl;
        return;
      }
    }
    // 0.2. 尝试重新规划前往终点的任务
    nav_msgs::msg::Path to_pose_plan;
    AStarStatus astar_status;
    {
      astar_planner_->setEdgeFlag(false); // 前往单个目标点的任务使用非贴边模式
      std::lock_guard<std::mutex> lock(costmap_mutex_);
      astar_status = astar_planner_->search(cur_pose_, goal_pose_, to_pose_plan);
      astar_planner_->resetPathOrientations(to_pose_plan);
    }
    // 0.3. 根据规划结果处理不同情况
    if (astar_status == AStarStatus::SUCCESS) {
      goto_end_blocked_ = false; // 重新规划成功，重置终点被遮挡标志
      std::cout << "成功生成从当前位姿到目标点的路径，路径点数: " << to_pose_plan.poses.size() << std::endl;
      to_pose_plan.poses.back().pose.orientation = goal_pose_.pose.orientation; // 强制将路径终点的朝向设置为目标点的朝向
      // 将生成的路径作为结果返回
      auto result = std::make_shared<StartSweepNav::Result>();
      if(to_pose_plan.poses.size() <= 4){
        result->fsm_state = FINISHED;
      } else {
        result->fsm_state = NORMAL_NAVIGATION;
      }
      result->path = to_pose_plan;
      goal_handle->succeed(result);
      last_goto_pose_path_ = to_pose_plan; // 记录最后一次成功计算的前往单个目标点的路径
      path_pub_->publish(to_pose_plan);
    } else {
      // 若终点不可达，则尝试在附近寻找安全终点
      if(astar_status == AStarStatus::ERROR_GOAL_INVALID){
        std::cout << "目标点不可达，尝试在附近寻找安全终点" << std::endl;
        goto_end_blocked_ = true; // 标记终点被遮挡
        geometry_msgs::msg::PoseStamped safe_goal;
        if(findSafeGoalAlongRay(goal_pose_, safe_goal)){
          std::cout << "成功找到安全终点，重新规划路径" << std::endl;
          {
            std::lock_guard<std::mutex> lock(costmap_mutex_);
            astar_status = astar_planner_->search(cur_pose_, safe_goal, to_pose_plan);
          }
          astar_planner_->resetPathOrientations(to_pose_plan);
          if(astar_status == AStarStatus::SUCCESS){
            to_pose_plan.poses.back().pose.orientation = safe_goal.pose.orientation; // 强制将路径终点的朝向设置为目标点的朝向
            // 将生成的路径作为结果返回
            auto result = std::make_shared<StartSweepNav::Result>();
            if(to_pose_plan.poses.size() <= 4){
              if(is_charging_point_){
                result->fsm_state = FAILED; // 充电点任务即使找到安全点也认为失败，因为安全点不是真正的目标点
                process_error_code(AStarStatus::ERROR_GOAL_INVALID, result);
                std::cout << "找到安全终点，但是充电点任务，返回失败" << std::endl;
              }else {
                result->fsm_state = FINISHED; // 如果不是充电点任务，找到安全点就认为完成，因为目标点不可达且安全点已经非常接近了
                std::cout << "找到安全终点，且不是充电点任务，直接返回完成状态" << std::endl;
              }
            } else {
              result->fsm_state = NORMAL_NAVIGATION;
            }
            result->path = to_pose_plan;
            goal_handle->succeed(result);
            last_goto_pose_path_ = to_pose_plan; // 记录最后一次成功计算的前往单个目标点的路径
            path_pub_->publish(to_pose_plan);
            return;
          }
        }
      }
      std::cout << "生成从当前位姿到目标点的路径失败，发送当前位置作为路径" << std::endl;
      auto result = std::make_shared<StartSweepNav::Result>();
      result->fsm_state = FAILED;
      plan.poses.push_back(cur_pose_);
      plan.poses.push_back(cur_pose_);
      process_error_code(astar_status, result);
      result->path = plan;
      goal_handle->succeed(result);
      publishTaskComplete();
    }
    return;
  }

  // 1. 检查是否是单纯的前往区域起点任务，如果是，则直接生成一条从当前位姿到区域起点的路径并返回结果
  if(goto_area_flag_){
    // 1.1. 检查 last_goto_path_ 是否可用
    if(!last_goto_path_.poses.empty()){
      last_goto_path_ = cutPathToCurrentPose(last_goto_path_); // 裁剪路径，去掉已经经过的部分
      // 检查路径是否存在障碍物
      if(isPathBlocked(last_goto_path_)){
        std::cout << "last_goto_path_存在障碍物，不能直接使用，重新规划" << std::endl;
      } else {
        std::cout << "last_goto_path_可用，直接使用" << std::endl;
        auto result = std::make_shared<StartSweepNav::Result>();
        if(last_goto_path_.poses.size() <= 8){ // 如果裁剪后路径长度不足8个点（0.4m），则认为已经非常接近终点，直接返回完成状态
          result->fsm_state = FINISHED;
          std::cout << "裁剪后路径长度不足8个点，直接返回完成状态" << std::endl;
          last_goto_path_.poses.clear(); // 清空路径，避免下次使用
          last_goto_path_.poses.push_back(cur_pose_); // 直接返回当前位置作为路径
          last_goto_path_.poses.push_back(cur_pose_);
          publishTaskComplete();
        } else {
          result->fsm_state = NORMAL_NAVIGATION;
        }
        result->path = last_goto_path_;
        goal_handle->succeed(result);
        path_pub_->publish(last_goto_path_);
        auto end_time = this->now();
        std::cout << "sweeper_planner 耗时: " << (end_time - start_time).seconds() << "秒" << std::endl;
        return;
      }
    }
    PathInfo& cur_path_info = sweep_path_info_;
    // 1.2. 先从 cur_index_ 开始寻找一个安全的终点索引区间
    size_t temp_end_index = cur_path_info.cur_index_;
    size_t safe_index_start, safe_index_end, safe_index_mid;
    if(findSafeIndex(cur_path_info.dense_path_, cur_path_info.cur_index_, safe_index_start, safe_index_end, obs_threshold_, safe_zone_length_)){
      safe_index_mid = (safe_index_start + safe_index_end) / 2;
      if(safe_index_start != 0){
        temp_end_index = safe_index_mid;
      }
    }

    // 1.3. 判断当前位置是否接近终点
    bool is_near_end = false;
    if(distanceBetweenPoses(cur_pose_, cur_path_info.dense_path_.poses[temp_end_index]) < 0.5){
      is_near_end = true;
    }
    cur_path_info.cur_index_ = temp_end_index; // 强制更新当前索引
    AStarStatus astar_status;
    // 1.4. 生成从当前位姿到安全终点的路径
    nav_msgs::msg::Path to_start_plan;
    {
      astar_planner_->setEdgeFlag(false); // 前往区域起点的任务使用非贴边模式
      std::lock_guard<std::mutex> lock(costmap_mutex_);
      astar_status = astar_planner_->search(cur_pose_, cur_path_info.dense_path_.poses[temp_end_index], to_start_plan);
      astar_planner_->resetPathOrientations(to_start_plan);
    }
    if (astar_status == AStarStatus::SUCCESS) {
      std::cout << "成功生成从当前位姿到区域起点的路径，路径点数: " << to_start_plan.poses.size() << std::endl;
      // 将生成的路径作为结果返回
      auto result = std::make_shared<StartSweepNav::Result>();
      result->fsm_state = NORMAL_NAVIGATION;
      if(is_near_end){
        result->fsm_state = FINISHED;
        std::cout << "当前位置接近区域起点，直接返回完成状态" << std::endl;
        publishTaskComplete();
      }
      result->path = to_start_plan;
      goal_handle->succeed(result);
      last_goto_path_ = to_start_plan; // 记录最后一次成功计算的前往区域起点的路径
    } else {
      std::cout << "生成从当前位姿到区域起点的路径失败，发送当前位置作为路径" << std::endl;
      auto result = std::make_shared<StartSweepNav::Result>();
      result->fsm_state = NORMAL_NAVIGATION;
      plan.poses.push_back(cur_pose_);
      plan.poses.push_back(cur_pose_);
      process_error_code(astar_status, result);
      result->path = plan;
      goal_handle->succeed(result);
    }
    path_pub_->publish(to_start_plan);
    auto end_time = this->now();
    std::cout << "sweeper_planner 耗时: " << (end_time - start_time).seconds() << "秒" << std::endl;
    return;
  }

  position_history_.push_back(cur_pose_);

  // 2. 检查任务是否被结束
  if (path_queue_.empty() || finish_flag_) {
    std::cout << "任务结束，发送结果并结束执行" << std::endl;
    // 记录当前路径索引
    if(!path_queue_.empty()){
      PathInfo& cur_path_info = path_queue_.front();
      std::string index_file = index_path_ + "/" + cur_task_id_ + "_" + cur_area_id_ + ".yaml";
      if (!saveIndexToYaml(index_file, cur_path_info.cur_index_)) {
        RCLCPP_WARN(get_logger(), "Failed to save current index");
      }
    }
    auto result = std::make_shared<StartSweepNav::Result>();
    result->fsm_state = FAILED;
    result->level = "ERROR";
    result->module = "PLN";
    result->number = 6;
    result->extra_msg = "Task timeout and failed";
    plan.poses.push_back(cur_pose_);
    plan.poses.push_back(cur_pose_);
    result->path = plan;
    result->ccpp_remain_time = 0.0;
    result->cur_area_percent = 0.0;
    result->coverage_rate = computeCoverageRate(position_history_, true);
    goal_handle->succeed(result);
    publishTaskComplete();
    clearSweepTaskHistory();
    return;
  }

  // 3. 判断是否要清除所有绕障路径
  if(path_queue_.size() > 1){
    auto& ccpp_path_info = path_queue_.front();
    auto& temp_end_pose = ccpp_path_info.dense_path_.poses[ccpp_path_info.cur_index_];
    // 如果当前位姿已经接近绕障路径的终点，并且当前位姿与绕障路径的终点之间没有障碍物，则认为绕障路径已经完成，可以清除所有绕障路径，继续沿着主路径前进
    if(distanceBetweenPoses(cur_pose_, temp_end_pose) < 2.0 && !isLineBlocked(cur_pose_, temp_end_pose)){
      std::cout << "当前位姿已经接近绕障路径的终点，清除所有绕障路径" << std::endl;
      while (path_queue_.size() > 1) {
        path_queue_.pop_back();
      }
    }
  }

  PathInfo& cur_path_info = path_queue_.back();

  // 4. 检查当前路径是否完成
  if (cur_path_info.cur_index_ + 6 > cur_path_info.safe_end_index_) {
    RCLCPP_INFO(get_logger(), "Current path completed");
    path_queue_.pop_back();
    // 检查任务是否正常完成
    if (path_queue_.empty()) {
      std::cout << "任务正常完成" << std::endl;
      auto result = std::make_shared<StartSweepNav::Result>();
      result->fsm_state = FINISHED;
      plan.poses.push_back(cur_pose_);
      plan.poses.push_back(cur_pose_);
      result->path = plan;
      result->ccpp_remain_time = 0.0;
      result->cur_area_percent = 0.0;
      result->coverage_rate = computeCoverageRate(position_history_, true);
      goal_handle->succeed(result);
      publishTaskComplete();
      clearSweepTaskHistory();
      return;
    }
  }

  // 5. 检查终点是否被遮挡，并计算安全终点
  cur_path_info.safe_end_index_ = cur_path_info.end_index_;
  for (int i = cur_path_info.end_index_; i >= 0; --i) {
    if (get_cost(cur_path_info.dense_path_.poses[i].pose) <= safe_threshold_) {
      cur_path_info.safe_end_index_ = i;
      break;
    }
  }
  if (cur_path_info.safe_end_index_ != cur_path_info.end_index_) {
    cur_path_info.end_blocked_ = true;
    RCLCPP_INFO(get_logger(), "终点被遮挡，安全终点为：%ld", cur_path_info.safe_end_index_);
  }

  // 6. 更新最近索引
  size_t prev_index = cur_path_info.cur_index_;
  cur_path_info.cur_index_ = findNearestWaypoint(cur_path_info.dense_path_, prev_index, cur_pose_);
  std::cout << "之前索引: " << prev_index << ", 当前索引: " << cur_path_info.cur_index_  
            << "，总索引: "<< cur_path_info.dense_path_.poses.size() << std::endl;

  // 7. 检查机器人是否卡住
  if (cur_path_info.cur_index_ == prev_index) {
    if(!is_stuck_){
      is_stuck_ = true;
      last_stuck_time_ = this->now();
    }
    // stuck_duration_ = (this->now() - last_stuck_time_).seconds();
    double current_stuck_duration = (this->now() - last_stuck_time_).seconds();
    if(current_stuck_duration - stuck_duration_ > 3.0){
      // 若前一次记录的停滞时间和当前的停滞时间相差过大，说明该规划器没有被tick(),可能是被外部暂停了，这时不需要更新停滞时间，保持原来的停滞时间不变
      std::cout << "停滞时间不更新，可能被外部暂停了，停滞时间: " << current_stuck_duration << "秒" << std::endl;
      if(current_stuck_duration > severe_stuck_timeout_ * 2){
        finish_flag_ = true;
        std::cout << "停滞时间过长，强制结束任务!!!!!!" << std::endl; // 如果停滞时间超过严重停滞超时时间的两倍，强制结束任务
      }
    } else {
      // 否则正常更新停滞时间
      stuck_duration_ = current_stuck_duration;
    }
  } else {
    is_stuck_ = false;
    added_index_num_ = 0;
    stuck_duration_ = 0.0; // 重置停滞持续时间
  }
  if(stuck_duration_ > severe_stuck_timeout_){
    // 清空所有路径，强制结束
    finish_flag_ = true;
    std::cout << "停滞时间过长，强制结束任务!!!!!!" << std::endl;
    // return;
  }
  std::cout << "当前停滞时间: " << stuck_duration_ << "秒" << std::endl;

  // 8. 根据 distance_to_path 判断是否需要调整参数
  double distance_to_path = distanceBetweenPoses(cur_pose_, cur_path_info.dense_path_.poses[cur_path_info.cur_index_]);
  adjustMultiplier(distance_to_path);
  std::cout << "当前位姿与路径的距离: " << distance_to_path << "米" << ", 安全区间放大倍数: " << safe_zone_multiplier_ << std::endl;

  auto result = std::make_shared<StartSweepNav::Result>();
  // 9. 执行状态机获取路径
  executeFSM(plan, result);

  if (plan.poses.empty()) {
    std::cout << "生成的路径为空，发送当前位置作为路径" << std::endl;
    plan.poses.push_back(cur_pose_);
    plan.poses.push_back(cur_pose_);
  }

  // 10. 返回结果
  result->fsm_state = fsm_state_;
  result->path = plan;
  result->ccpp_remain_time = cur_path_info.remain_times_.empty() ? 0.0 : cur_path_info.remain_times_[std::min(cur_path_info.cur_index_, cur_path_info.remain_times_.size() - 1)];
  result->cur_area_percent = static_cast<double>(cur_path_info.cur_index_) / cur_path_info.dense_path_.poses.size();
  {
    if((this->now() - last_compute_coverage_time_).seconds() > 10.0){ // 每10秒更新一次覆盖率
      double coverage_rate = computeCoverageRate(position_history_, false);
      result->coverage_rate = coverage_rate;
      std::cout << "当前覆盖率: " << coverage_rate * 100.0 << "%" << std::endl;
      last_compute_coverage_time_ = this->now();
    } else {
      result->coverage_rate = -1.0; // -1表示本次结果没有更新覆盖率，保持之前的覆盖率值不变
    }
  }
  goal_handle->succeed(result);

  {
    // 发布当前区域进度和预估剩余时间
    std_msgs::msg::Float64 cur_area_percent_msg;
    cur_area_percent_msg.data = result->cur_area_percent;
    cur_area_percent_pub_->publish(cur_area_percent_msg);
    std_msgs::msg::Float64 remain_time_msg;
    remain_time_msg.data = result->ccpp_remain_time;
    remain_time_pub_->publish(remain_time_msg);

    // 发布可视化路径
    std::cout << "sweeper_planner send path size(): " << plan.poses.size() << std::endl;
    path_pub_->publish(plan);
    if(!path_queue_.empty()){
      dense_path_pub_->publish(path_queue_.front().dense_path_);
    }

    // 可视化当前绕障路径
    if(path_queue_.size() >= 2){
      auto obs_avoidance_path_ = path_queue_.back().dense_path_;
      obs_path_pub_->publish(obs_avoidance_path_);
    }
  
    // 定时保存当前路径索引
    if ((this->now() - last_index_save_time_).seconds() > index_save_interval_ && path_queue_.size() == 1) {
      std::string index_file = index_path_ + "/" + cur_task_id_ + "_" + cur_area_id_ + ".yaml";
      if (saveIndexToYaml(index_file, cur_path_info.cur_index_)) {
        RCLCPP_INFO(get_logger(), "Saved current index: %zu to %s", cur_path_info.cur_index_, index_file.c_str());
      } else {
        RCLCPP_WARN(get_logger(), "Failed to save current index to %s", index_file.c_str());
      }
      last_index_save_time_ = this->now();
    }
  }
  auto end_time = this->now();
  std::cout << "sweeper_planner 耗时: " << (end_time - start_time).seconds() << "秒" << std::endl;
}

// ==================== FSM主函数 ====================

void SweepNavActionServer::executeFSM(nav_msgs::msg::Path& plan, std::shared_ptr<StartSweepNav::Result> result) {
  if (path_queue_.empty()) {
    return;
  }

  PathInfo& path_info = path_queue_.back();

  switch (fsm_state_) {
    case NORMAL_NAVIGATION:
      handleNormalNavigation(path_info, plan, result);
      break;
    case WAITING_AT_OBSTACLE:
      handleWaitingAtObstacle(path_info, plan, result);
      break;
    case OBSTACLE_AVOIDANCE:
      handleObstacleAvoidance(path_info, plan, result);
      break;
    default:
      break;
  }
}

// ==================== FSM状态处理函数 ====================

void SweepNavActionServer::handleNormalNavigation(PathInfo& path_info, nav_msgs::msg::Path& plan, std::shared_ptr<StartSweepNav::Result>& result) {
  std::cout << "状态: 正常导航" << std::endl;
  // publishSpeedLimit(0.0);

  // 正常导航下若卡住，则增加额外路径长度
  if(stuck_duration_ > stuck_normal_timeout_){
    // path_info.cur_index_++;
    // RCLCPP_WARN(get_logger(), "停滞时间过长，强制推进索引到: %zu", path_info.cur_index_);
    added_index_num_++;
    std::cout << "正常导航状态下，机器人可能卡住了，已追加索引数: " << added_index_num_ << std::endl;
  }

  // 从预计算的终端索引向量中获取当前段的终点
  size_t cur_end_index = path_info.cur_end_index_vec_[path_info.cur_index_ + added_index_num_];
  // 确保不超过安全终点索引
  cur_end_index = std::min(cur_end_index, path_info.safe_end_index_);
  // 确保终点索引不小于当前索引
  cur_end_index = std::max(cur_end_index, path_info.cur_index_);

  size_t obstacle_idx;
  // 检查从当前位置到终点的路径段中是否存在障碍物
  bool has_obstacle = checkObstacleInPath(path_info, path_info.cur_index_, cur_end_index, obstacle_idx, obstacle_check_length_);

  // 如果检测到障碍物，切换到等待障碍物状态
  if (has_obstacle) {
    RCLCPP_INFO(get_logger(), "检测到障碍 at %zu，切换到停障状态", obstacle_idx);
    fsm_state_ = WAITING_AT_OBSTACLE;
    last_obstacle_time_ = this->now();
    // 生成停障路径，提前在障碍物前停止
    generateStopPath(path_info, obstacle_idx, plan);
  } else {
    // 没有障碍物，生成正常导航路径
    generateNormalPath(path_info, plan);
  }
  // 最后检查当前位置距离当前索引的距离，如果过远，则使用A*连接当前位姿和索引位姿
  const double dist_to_index = distanceBetweenPoses(cur_pose_, path_info.dense_path_.poses[path_info.cur_index_]);
  if (dist_to_index > 1.0) {
    std::cout << "当前位置距离当前索引位置过远（%.2f m），使用A*连接" << dist_to_index << std::endl;
    astar_planner_->setEdgeFlag(false); // A*连接时使用非贴边模式
    nav_msgs::msg::Path astar_path;
    AStarStatus astar_status;
    {
      std::lock_guard<std::mutex> lock(costmap_mutex_);
      astar_status = astar_planner_->search(cur_pose_, path_info.dense_path_.poses[path_info.cur_index_], astar_path);
      astar_planner_->resetPathOrientations(astar_path);
    }
    if (astar_status == AStarStatus::SUCCESS) {
      // 将A*路径的点插入到当前路径的前面
      std::vector<geometry_msgs::msg::PoseStamped> new_poses;
      new_poses.reserve(astar_path.poses.size() + plan.poses.size());
      new_poses.insert(new_poses.end(), astar_path.poses.begin(), astar_path.poses.end());
      new_poses.insert(new_poses.end(), plan.poses.begin(), plan.poses.end());
      plan.poses = new_poses;
    } else {
      std::cout << "A*连接失败，继续使用原路径" << std::endl;
      process_error_code(astar_status, result);
    }
  }
}

void SweepNavActionServer::handleWaitingAtObstacle(PathInfo& path_info, nav_msgs::msg::Path& plan, std::shared_ptr<StartSweepNav::Result>& result) {
  std::cout << "状态: 等待障碍物" << std::endl;

  // 从预计算的终端索引向量中获取当前段的终点
  size_t cur_end_index = path_info.cur_end_index_vec_[path_info.cur_index_ + added_index_num_];
  // 确保不超过安全终点索引
  cur_end_index = std::min(cur_end_index, path_info.safe_end_index_);
  // 确保终点索引不小于当前索引
  cur_end_index = std::max(cur_end_index, path_info.cur_index_);

  size_t obstacle_idx;
  // 1. 检查从当前位置到终点的路径段中是否存在障碍物
  bool has_obstacle = checkObstacleInPath(path_info, path_info.cur_index_, cur_end_index, obstacle_idx, obstacle_check_length_);

  // 如果障碍物已消失，切换回正常导航状态
  if (!has_obstacle) {
    fsm_state_ = NORMAL_NAVIGATION;
    std::cout << "障碍物已清除，切换回正常导航状态" << std::endl;
    generateNormalPath(path_info, plan);
    return;
  }

  // 2. 尝试在障碍物后方寻找安全区域
  size_t safe_index_start, safe_index_end, safe_index_mid;
  if (!findSafeIndex(path_info.dense_path_, obstacle_idx, safe_index_start, safe_index_end, obs_threshold_, safe_zone_length_)) {
    // 未找到安全区域，返回停障路径
    generateStopPath(path_info, obstacle_idx, plan);
    std::cout << "未找到安全区域，结束当前路径" << std::endl;
    if (path_queue_.size() > 1) {
      path_queue_.pop_back();
    } else {
      path_queue_.front().safe_end_index_ = path_queue_.front().cur_index_ +3; // 强制将安全终点设置在当前索引的前3个点，迫使机器人停在当前索引附近
    }
    return;
  }
  std::cout << "找到安全区域: " << safe_index_start << " ~ " << safe_index_end << std::endl;

  // 取安全区域的中间点作为绕障目标点
  safe_index_mid = (safe_index_start + safe_index_end) / 2;
  geometry_msgs::msg::PoseStamped safe_pose = path_info.dense_path_.poses[safe_index_mid];

  // 停障模式下，a*切换到非贴边模式
  astar_planner_->setEdgeFlag(false);

  // 使用A*规划器计算从当前位置到安全点的绕障路径
  nav_msgs::msg::Path obs_path;
  AStarStatus astar_status;
  {
    std::lock_guard<std::mutex> lock(costmap_mutex_);
    astar_status = astar_planner_->search(cur_pose_, safe_pose, obs_path);
    astar_planner_->resetPathOrientations(obs_path);
  }
  if (astar_status != AStarStatus::SUCCESS) {
    // 绕障路径规划失败，返回停障路径
    generateStopPath(path_info, obstacle_idx, plan);
    std::cout << "绕障路径规划失败，继续等待" << std::endl;
    process_error_code(astar_status, result);
    return;
  }

  // 3. 计算绕障路径与原始路径的相似度
  bool similar_flag = calculatePathSimilarity(obs_path, path_info.cur_index_, safe_index_mid);

  // 如果路径相似度低（绕障路径显著长或短），将该路径插入队列，并切换到正常导航状态
  if (!similar_flag) {
    // 生成停障路径
    generateStopPath(path_info, obstacle_idx, plan);
    // 检查是否超过等待时间阈值
    if ((this->now() - last_obstacle_time_).seconds() > obstacle_wait_time_) {
      std::cout << "停障的时间超过阈值，强制执行绕障路径" << std::endl;
      // 超时，首先更新当前路径索引
      path_info.cur_index_ = safe_index_mid;
      // 将绕障路径加入路径队列，强制执行
      PathInfo new_path_info;
      new_path_info.dense_path_ = obs_path;
      // 初始化新路径的各项参数
      new_path_info.end_index_ = new_path_info.dense_path_.poses.size() - 1;
      new_path_info.safe_end_index_ = new_path_info.dense_path_.poses.size() - 1;
      new_path_info.cumulative_distances_ = precomputeCumulativeDistances(new_path_info.dense_path_);
      new_path_info.cur_end_index_vec_ = precomputeEndIndices(new_path_info.dense_path_, new_path_info.cumulative_distances_, expect_distance_);
      // 将新路径加入队列
      path_queue_.emplace_back(new_path_info);
      // 切换回正常导航状态，开始执行绕障路径
      fsm_state_ = NORMAL_NAVIGATION;
      // 停滞时间重置
      is_stuck_ = false;
      stuck_duration_ = 0.0;
    }
  } else {
    // 路径相似度高，切换到避障状态
    fsm_state_ = OBSTACLE_AVOIDANCE;
    plan.poses = obs_path.poses;
    std::cout << "绕障路径相似度高，切换到绕障状态" << std::endl;
  }
}

void SweepNavActionServer::handleObstacleAvoidance(PathInfo& path_info, nav_msgs::msg::Path& plan, std::shared_ptr<StartSweepNav::Result>& result) {
  std::cout << "状态: 避障" << std::endl;

  pubObsStatus();
  // // 发布限速
  // publishSpeedLimit(obs_speed_limit_);

  // 从预计算的终端索引向量中获取当前段的终点
  size_t cur_end_index = path_info.cur_end_index_vec_[path_info.cur_index_ + added_index_num_];
  // 确保不超过安全终点索引
  cur_end_index = std::min(cur_end_index, path_info.safe_end_index_);
  // 确保终点索引不小于当前索引
  cur_end_index = std::max(cur_end_index, path_info.cur_index_);

  size_t obstacle_idx;
  // 检查前方路径是否还有障碍物
  bool has_obstacle = checkObstacleInPath(path_info, path_info.cur_index_, cur_end_index, obstacle_idx, obstacle_check_length_);

  // 如果障碍物已清除，切换回正常导航
  if (!has_obstacle) {
    std::cout << "障碍物已清除，切换回正常导航状态" << std::endl;
    fsm_state_ = NORMAL_NAVIGATION;
    generateNormalPath(path_info, plan);
    return;
  }

  // 寻找安全区域
  size_t safe_index_start, safe_index_end, safe_index_mid;
  if (!findSafeIndex(path_info.dense_path_, obstacle_idx, safe_index_start, safe_index_end, obs_threshold_, safe_zone_length_)) {
    std::cout << "绕障过程中未找到安全区域，继续等待" << std::endl;
    // 生成停障路径
    generateStopPath(path_info, obstacle_idx, plan);
    // 找不到安全区域，退回等待障碍物状态
    fsm_state_ = WAITING_AT_OBSTACLE;
    last_obstacle_time_ = this->now();
    return;
  }

  RCLCPP_INFO(get_logger(), "found safe index: %zu ~ %zu", safe_index_start, safe_index_end);
  safe_index_mid = (safe_index_start + safe_index_end) / 2;
  geometry_msgs::msg::PoseStamped safe_pose = path_info.dense_path_.poses[safe_index_mid];

  // 检查是否接近绕障的目标终点，如果接近则直接切换回正常导航状态;
  if (distanceBetweenPoses(cur_pose_, safe_pose) < 0.5) {
    std::cout << "接近绕障目标点，直接切换回正常导航状态" << std::endl;
    // 强制更新当前索引到安全点索引
    path_info.cur_index_ = safe_index_mid;
    fsm_state_ = NORMAL_NAVIGATION;
    generateNormalPath(path_info, plan);
    return;
  }

  // 检查是否需要调整为非贴边绕障
  if(stuck_duration_ > obstacle_timeout_ / 2.0){
    std::cout << "绕障停滞时间过半，调整为非贴边绕障" << std::endl;
    astar_planner_->setEdgeFlag(false); // 关闭贴边，启用非贴边绕障
  } else {
    astar_planner_->setEdgeFlag(true); // 开启贴边，优先贴边绕障
  }

  // 重新规划绕障路径
  nav_msgs::msg::Path obs_path;
  AStarStatus astar_status;
  {
    std::lock_guard<std::mutex> lock(costmap_mutex_);
    astar_status = astar_planner_->search(cur_pose_, safe_pose, obs_path);
    astar_planner_->resetPathOrientations(obs_path);
  }
  if (astar_status != AStarStatus::SUCCESS) {
    std::cout << "绕障路径重新规划失败，继续等待" << std::endl;
    // 生成停障路径
    generateStopPath(path_info, obstacle_idx, plan);
    // 规划失败，退回等待状态
    fsm_state_ = WAITING_AT_OBSTACLE;
    last_obstacle_time_ = this->now();
    process_error_code(astar_status, result);
    return;
  }

  // 如果停滞时间过长，将绕障路径直接插入队列，强制执行
  if(stuck_duration_ > obstacle_timeout_){
    std::cout << "绕障的停滞时间超过阈值，强制执行绕障路径" << std::endl;
    // 超时，首先更新当前路径索引
    path_info.cur_index_ = safe_index_mid;
    // 将绕障路径加入路径队列，强制执行
    PathInfo new_path_info;
    new_path_info.dense_path_ = obs_path;
    // 初始化新路径的各项参数
    new_path_info.end_index_ = new_path_info.dense_path_.poses.size() - 1;
    new_path_info.safe_end_index_ = new_path_info.dense_path_.poses.size() - 1;
    new_path_info.cumulative_distances_ = precomputeCumulativeDistances(new_path_info.dense_path_);
    new_path_info.cur_end_index_vec_ = precomputeEndIndices(new_path_info.dense_path_, new_path_info.cumulative_distances_, expect_distance_);
    // 将新路径加入队列
    path_queue_.emplace_back(new_path_info);
    // 切换回正常导航状态，开始执行绕障路径
    fsm_state_ = NORMAL_NAVIGATION;
    // 停滞时间重置
    is_stuck_ = false;
    stuck_duration_ = 0.0;
    return;
  }

  // 再次评估路径相似度
  bool similar_flag = calculatePathSimilarity(obs_path, path_info.cur_index_, safe_index_mid);

  if (similar_flag) {
    // 相似度高，继续使用绕障路径
    plan.poses = obs_path.poses;
    if(plan.poses.size() <= 40){
      // 继续往后插入 extra_obs_path_size_ 长度的路径
      size_t safe_index_extra = std::min(safe_index_mid + extra_obs_path_size_, path_info.safe_end_index_);
      safe_index_extra = std::max(safe_index_extra, safe_index_mid);
      plan.poses.insert(plan.poses.end(),
                      path_info.dense_path_.poses.begin() + safe_index_mid,
                      path_info.dense_path_.poses.begin() + safe_index_extra);
    }
  } else {
    std::cout << "绕障路径相似度低，切换到等待状态" << std::endl;
    // 生成停障路径
    generateStopPath(path_info, obstacle_idx, plan);
    // 相似度低，退回等待状态
    fsm_state_ = WAITING_AT_OBSTACLE;
    last_obstacle_time_ = this->now();
  }
}

// ==================== 辅助函数实现 ====================
void SweepNavActionServer::setGoalTolerances(double xy_tol, double yaw_tol)
{
  std_msgs::msg::Float64MultiArray msg;
  msg.data.push_back(xy_tol);
  msg.data.push_back(yaw_tol);
  param_adjust_pub_->publish(msg);
}

void SweepNavActionServer::resetParamsToOriginal(){
  // setGoalTolerances(original_xy_goal_tolerance_, original_yaw_goal_tolerance_);

  // RCLCPP_WARN(get_logger(), "===== 恢复默认参数 =====");
}

void SweepNavActionServer::applyStartSweepParams(){
  // setGoalTolerances(original_xy_goal_tolerance_, original_yaw_goal_tolerance_);

  // std::cout << "===== 进入 start_sweep 模式：恢复到位检查 =====" << std::endl;
}

void SweepNavActionServer::applyGotoAreaParams(){
  // setGoalTolerances(0.5, 2.0);

  // std::cout << "===== 进入 goto_area 模式：放宽到位检查 =====" << std::endl;
}

void SweepNavActionServer::process_error_code(const AStarStatus& status, std::shared_ptr<StartSweepNav::Result>& result) {
  switch (status) {
    case AStarStatus::ERROR_START_INVALID:
      result->level = "WARNING";
      result->module = "PLN";
      result->number = 1;
      result->extra_msg = "Start pose is occupied";
      break;
    case AStarStatus::ERROR_GOAL_INVALID:
      result->level = "WARNING";
      result->module = "PLN";
      result->number = 2;
      result->extra_msg = "Goal pose is occupied";
      break;
    case AStarStatus::ERROR_START_OUT_OF_MAP:
      result->level = "WARNING";
      result->module = "PLN";
      result->number = 3;
      result->extra_msg = "Start pose is out of map";
      break;
    case AStarStatus::ERROR_GOAL_OUT_OF_MAP:
      result->level = "WARNING";
      result->module = "PLN";
      result->number = 4;
      result->extra_msg = "Goal pose is out of map";
      break;
    case AStarStatus::ERROR_NO_PATH_FOUND:
      result->level = "WARNING";
      result->module = "PLN";
      result->number = 5;
      result->extra_msg = "No path found";
      break;
    default:
      result->level = "";
  }
}

bool SweepNavActionServer::isPathBlocked(const nav_msgs::msg::Path & path) {
  for (const auto & pose : path.poses) {
    if (get_cost(pose.pose) >= 253) {
      return true;
    }
  }
  return false;
}

bool SweepNavActionServer::isLineBlocked(const geometry_msgs::msg::PoseStamped & p1, const geometry_msgs::msg::PoseStamped & p2){
  double dx = p2.pose.position.x - p1.pose.position.x;
  double dy = p2.pose.position.y - p1.pose.position.y;
  double distance = std::hypot(dx, dy);
  int steps = static_cast<int>(distance / 0.1); // 每0.1米检查一个点
  for (int i = 0; i <= steps; ++i) {
    double ratio = static_cast<double>(i) / steps;
    geometry_msgs::msg::PoseStamped intermediate_pose;
    intermediate_pose.pose.position.x = p1.pose.position.x + ratio * dx;
    intermediate_pose.pose.position.y = p1.pose.position.y + ratio * dy;
    if (get_cost(intermediate_pose.pose) >= 253) {
      return true;
    }
  }
  return false;
}

nav_msgs::msg::Path SweepNavActionServer::cutPathToCurrentPose(const nav_msgs::msg::Path & path){
  nav_msgs::msg::Path new_path;
  new_path.header = path.header;
  double min_distance_sq = std::numeric_limits<double>::max();
  size_t nearest_index = 0;
  size_t max_check_index = std::min(static_cast<size_t>(20), path.poses.size()); // 最多检查前20个点
  for(size_t i = 0; i < max_check_index; ++i){
    double dist_sq = distanceSquaredBetweenPoses(cur_pose_, path.poses[i]);
    if(dist_sq < min_distance_sq){
      min_distance_sq = dist_sq;
      nearest_index = i;
    }
  }
  new_path.poses.insert(new_path.poses.end(), path.poses.begin() + static_cast<std::ptrdiff_t>(nearest_index), path.poses.end());
  return new_path;
}

unsigned char SweepNavActionServer::get_cost(const geometry_msgs::msg::Pose& pose) {
  std::lock_guard<std::mutex> lock(costmap_mutex_);
  if (!costmap_) return 255;
  unsigned int x, y;
  if (!costmap_->worldToMap(pose.position.x, pose.position.y, x, y)) {
    return 255;
  }
  return costmap_->getCost(x, y);
}

unsigned char SweepNavActionServer::get_cost(const double& x, const double& y) {
  std::lock_guard<std::mutex> lock(costmap_mutex_);
  if (!costmap_) return 255;
  unsigned int x_idx, y_idx;
  if (!costmap_->worldToMap(x, y, x_idx, y_idx)) {
    return 255;
  }
  return costmap_->getCost(x_idx, y_idx);
}

bool SweepNavActionServer::updateCurrentPoseFromTF() {
  try {
    auto tf = tf_buffer_->lookupTransform(global_frame_, base_frame_,
                                          tf2::TimePointZero, tf2::durationFromSec(0.05));
    geometry_msgs::msg::PoseStamped p;
    p.header.frame_id = tf.header.frame_id;
    p.header.stamp = tf.header.stamp;
    p.pose.position.x = tf.transform.translation.x;
    p.pose.position.y = tf.transform.translation.y;
    p.pose.position.z = tf.transform.translation.z;
    p.pose.orientation = tf.transform.rotation;
    cur_pose_ = p;
    return true;
  } catch (...) {
    return false;
  }
}

// ==================== 路径处理辅助函数 ====================

bool SweepNavActionServer::checkObstacleInPath(const PathInfo& path_info, 
  const size_t start_idx, const size_t end_idx, size_t& obstacle_idx, const size_t check_length){
  // 只检查从当前索引开始的 check_length 长度的路径段，避免过远的障碍物影响当前决策
  for (size_t i = start_idx; i < end_idx && i < start_idx + check_length; ++i) {
    if (get_cost(path_info.dense_path_.poses[i].pose) >= obs_threshold_) {
      obstacle_idx = i;
      return true;
    }
  }
  return false;
}

void SweepNavActionServer::generateStopPath(const PathInfo& path_info, const size_t obstacle_idx, nav_msgs::msg::Path& plan) {
  if(path_info.cur_index_ + stop_distance_ >= obstacle_idx){
    // 接近障碍物时，生成原地等待路径
    plan.poses.push_back(cur_pose_);
    plan.poses.push_back(cur_pose_);
  } else {
    // 否则生成停在障碍前的路径
    plan.poses.insert(plan.poses.end(), 
      path_info.dense_path_.poses.begin() + static_cast<std::ptrdiff_t>(path_info.cur_index_),
      path_info.dense_path_.poses.begin() + static_cast<std::ptrdiff_t>(obstacle_idx - stop_distance_));
  }
}

void SweepNavActionServer::generateNormalPath(const PathInfo& path_info, nav_msgs::msg::Path& plan) {
  // 计算目标索引
  size_t cur_end_index = path_info.cur_end_index_vec_[path_info.cur_index_ + added_index_num_];
  // 从预计算的终端索引向量中获取当前段的终点，并确保不超过安全终点索引
  cur_end_index = std::min(cur_end_index, path_info.safe_end_index_);
  // 确保终点索引不小于当前索引
  cur_end_index = std::max(cur_end_index, path_info.cur_index_);
  std::cout << "生成正常路径，当前索引: " << path_info.cur_index_ << ", 终点索引: " << cur_end_index << std::endl;
  plan.poses.insert(
      plan.poses.end(),
      path_info.dense_path_.poses.begin() + static_cast<std::ptrdiff_t>(path_info.cur_index_),
      path_info.dense_path_.poses.begin() + static_cast<std::ptrdiff_t>(cur_end_index));
}

// ==================== 路径生成与处理函数 ====================

bool SweepNavActionServer::findSafeIndex(
    const nav_msgs::msg::Path& path, const size_t start_index,
    size_t& safe_index_start, size_t& safe_index_end,
    const unsigned char cost_threshold, size_t min_length) {

  std::lock_guard<std::mutex> lock(costmap_mutex_);
  if (!costmap_) return false;

  if (min_length == 0 || min_length > path.poses.size()) {
    return false;
  }

  // 应用 safe_zone_multiplier_ 对最小长度进行动态调整
  size_t adjusted_min_length = static_cast<size_t>(min_length * safe_zone_multiplier_);

  size_t rest_size = std::max(path.poses.size() - start_index - 1, static_cast<size_t>(10));
  size_t cur_min_length = adjusted_min_length >= rest_size ? rest_size : adjusted_min_length;
  size_t consecutive_safe = 0;
  size_t start_of_segment = start_index;

  for (size_t i = start_index; i < path.poses.size(); i++) {
    unsigned int x, y;
    if (!costmap_->worldToMap(path.poses[i].pose.position.x, path.poses[i].pose.position.y, x, y)) {
      consecutive_safe = 0;
      start_of_segment = i + 1;
      continue;
    }

    if (costmap_->getCost(x, y) < cost_threshold) {
      consecutive_safe++;
      if (consecutive_safe == 1) {
        start_of_segment = i;
      }
      if (consecutive_safe >= cur_min_length) {
        safe_index_start = start_of_segment;
        safe_index_end = start_of_segment + cur_min_length;
        // std::cout << "safe_index_zone: " << safe_index_start << " ~ " << safe_index_end << std::endl;
        return true;
      }
    } else {
      consecutive_safe = 0;
      start_of_segment = i + 1;
    }
  }
  return false;
}

std::vector<double> SweepNavActionServer::precomputeCumulativeDistances(const nav_msgs::msg::Path& path) {
  std::vector<double> cumulative_distances;
  if (path.poses.empty()) {
    return cumulative_distances;
  }
  double distance = 0.0;
  cumulative_distances.push_back(distance);
  for (size_t i = 1; i < path.poses.size(); i++) {
    double dx = path.poses[i].pose.position.x - path.poses[i-1].pose.position.x;
    double dy = path.poses[i].pose.position.y - path.poses[i-1].pose.position.y;
    distance += std::sqrt(dx*dx + dy*dy);
    cumulative_distances.push_back(distance);
  }
  return cumulative_distances;
}

std::vector<double> SweepNavActionServer::precomputeCumulativeDistances(const nav_msgs::msg::Path& dense_path, const std::vector<double>& curvatures){
  std::vector<double> cumulative_distances;
  const auto& poses = dense_path.poses;
  size_t n = poses.size();
  cumulative_distances.resize(n);
  cumulative_distances[0] = 0.0;  // 起点到自身距离为0

  for (size_t k = 1; k < n; ++k) {
    const auto& prev_pose = poses[k - 1];
    const auto& curr_pose = poses[k];
    double dist = distanceBetweenPoses(prev_pose, curr_pose);
    // 使用 带曲率加权的 累计距离
    if(curvatures[k] > 6.5){
      dist *= 7.0;
    } else if (curvatures[k] > 0.5){
      dist *= (1.0 + (curvatures[k]-0.5));
    }
    cumulative_distances[k] = cumulative_distances[k - 1] + dist;
  }
  return cumulative_distances;
}

std::vector<size_t> SweepNavActionServer::precomputeEndIndices(const nav_msgs::msg::Path& path,
    const std::vector<double>& cumulative_distances, double expect_distance) {
  std::vector<size_t> cur_end_index_vec;
  if (cumulative_distances.empty()) {
    return cur_end_index_vec;
  }
  const auto& poses = path.poses;
  size_t n = poses.size();
  cur_end_index_vec.resize(n);
  for (size_t cur_index = 0; cur_index < n; ++cur_index) {
    double start_dist = cumulative_distances[cur_index];
    size_t end_index = cur_index;  // 初始化为自身（若后续无满足条件的点则保留）

    // 从cur_index的下一个点开始查找
    for (size_t k = cur_index + 1; k < n; ++k) {
      double delta_dist = cumulative_distances[k] - start_dist;
      if (delta_dist >= expect_distance) {
        end_index = k;
        break;  // 找到第一个满足条件的点即退出
      }
    }

    // 若遍历到终点仍不足expect_distance，则终端索引为最后一个点
    if (end_index == cur_index) {
      end_index = n - 1;
    }

    cur_end_index_vec[cur_index] = end_index;
  }
  return cur_end_index_vec;
}

nav_msgs::msg::Path SweepNavActionServer::cleanPath(const nav_msgs::msg::Path& path, const double& distance_threshold) {
  nav_msgs::msg::Path cleaned_path;
  cleaned_path.header = path.header;
  if (path.poses.empty()) {
    return cleaned_path;
  }
  cleaned_path.poses.push_back(path.poses[0]);
  for (size_t i = 1; i < path.poses.size(); i++) {
    double dx = path.poses[i].pose.position.x - cleaned_path.poses.back().pose.position.x;
    double dy = path.poses[i].pose.position.y - cleaned_path.poses.back().pose.position.y;
    double distance = std::sqrt(dx*dx + dy*dy);
    if (distance > distance_threshold) {
      cleaned_path.poses.push_back(path.poses[i]);
    }
  }
  return cleaned_path;
}

size_t SweepNavActionServer::findNearestWaypoint(const nav_msgs::msg::Path& path, const size_t start_index,
    const geometry_msgs::msg::PoseStamped & current_pose, const size_t max_interval) {
  if (path.poses.empty()) {
    return 0;
  }
  size_t end_index = std::min(path.poses.size() - 1, start_index + max_interval);
  size_t nearest_index = start_index;
  double min_distance = std::pow(current_pose.pose.position.x - path.poses[start_index].pose.position.x, 2) +
                        std::pow(current_pose.pose.position.y - path.poses[start_index].pose.position.y, 2);
  for (size_t i = start_index + 1; i <= end_index; i++) {
    double dx = current_pose.pose.position.x - path.poses[i].pose.position.x;
    double dy = current_pose.pose.position.y - path.poses[i].pose.position.y;
    double distance = dx*dx + dy*dy;
    if (distance < min_distance) {
      min_distance = distance;
      nearest_index = i;
    }
  }
  return nearest_index;
}

bool SweepNavActionServer::readPathFromYaml(const std::string& file_path,
                                    nav_msgs::msg::Path& path, PolygonWithHoles2D& pwh) {
  // 1. 初始化输出路径（清空原有数据，避免残留）
  path.poses.clear();
  path.header.frame_id = "";
  path.header.stamp = rclcpp::Time(0);  // 初始化为0时刻（可根据需求调整）

  try {
    // 2. 检查文件是否存在且可读取
    std::ifstream fin(file_path);
    if (!fin.is_open()) {
      throw std::runtime_error("无法打开文件：" + file_path +
                               "（可能路径错误或权限不足）");
    }
    fin.close();  // 验证后关闭，由YAML::LoadFile重新读取

    // 3. 加载并解析YAML文件
    YAML::Node root = YAML::LoadFile(file_path);

    // 4. 解析frame_id（必选字段，缺失则失败）
    if (!root["frame_id"] || !root["frame_id"].IsScalar()) {
      throw std::runtime_error(
          "YAML文件缺失或格式错误：'frame_id'（需为字符串类型）");
    }
    path.header.frame_id = root["frame_id"].as<std::string>();
    RCLCPP_INFO(rclcpp::get_logger("StraightLine"), "解析到坐标系：%s",
                path.header.frame_id.c_str());

    // 5. 解析num_points（必选字段，用于校验点数量一致性）
    if (!root["num_points"] || !root["num_points"].IsScalar()) {
      throw std::runtime_error(
          "YAML文件缺失或格式错误：'num_points'（需为整数类型）");
    }
    size_t yaml_num_points = root["num_points"].as<size_t>();
    if (yaml_num_points <= 0) {
      throw std::runtime_error("'num_points'无效：" +
                               std::to_string(yaml_num_points) +
                               "（需为正整数）");
    }

    // 6. 解析points数组（必选字段，存储所有路径点）
    if (!root["points"] || !root["points"].IsSequence()) {
      throw std::runtime_error(
          "YAML文件缺失或格式错误：'points'（需为数组类型）");
    }
    YAML::Node points_node = root["points"];

    // 校验points数组长度与num_points一致性
    if (points_node.size() != yaml_num_points) {
      RCLCPP_WARN(
          rclcpp::get_logger("StraightLine"),
          "points数组长度（%zu）与num_points（%ld）不匹配，以实际数组长度为准",
          points_node.size(), yaml_num_points);
    }

    // 7. 遍历解析每个路径点（x/y为必选，index用于日志辅助）
    for (size_t i = 0; i < points_node.size(); ++i) {
      YAML::Node point_node = points_node[i];

      // 解析index（可选字段，用于日志定位）
      int point_index = -1;
      if (point_node["index"] && point_node["index"].IsScalar()) {
        point_index = point_node["index"].as<int>();
      }

      // 解析x坐标（必选）
      if (!point_node["x"] || !point_node["x"].IsScalar()) {
        throw std::runtime_error("路径点" +
                                 (point_index >= 0
                                      ? "index=" + std::to_string(point_index)
                                      : "第" + std::to_string(i) + "个") +
                                 "缺失或格式错误：'x'（需为数值类型）");
      }
      double x = point_node["x"].as<double>();

      // 解析y坐标（必选）
      if (!point_node["y"] || !point_node["y"].IsScalar()) {
        throw std::runtime_error("路径点" +
                                 (point_index >= 0
                                      ? "index=" + std::to_string(point_index)
                                      : "第" + std::to_string(i) + "个") +
                                 "缺失或格式错误：'y'（需为数值类型）");
      }
      double y = point_node["y"].as<double>();

      // 8. 构造PoseStamped并添加到路径
      geometry_msgs::msg::PoseStamped pose;
      pose.header = path.header;  // 继承路径的frame_id和stamp
      pose.pose.position.x = x;
      pose.pose.position.y = y;
      pose.pose.position.z = 0.0;  // 2D路径默认z=0（可根据需求调整）

      // 姿态默认单位四元数（无旋转，可根据需求修改）
      pose.pose.orientation.w = 1.0;
      pose.pose.orientation.x = 0.0;
      pose.pose.orientation.y = 0.0;
      pose.pose.orientation.z = 0.0;

      path.poses.push_back(pose);

      // 日志输出解析结果（可选，便于调试）
      RCLCPP_DEBUG(
          rclcpp::get_logger("StraightLine"), "解析路径点 %s：(x=%.6f, y=%.6f)",
          (point_index >= 0 ? ("index=" + std::to_string(point_index)).c_str()
                            : ("第" + std::to_string(i) + "个").c_str()),
          x, y);
    }

    // 9. 解析完成，验证路径非空
    if (path.poses.empty()) {
      throw std::runtime_error("YAML文件中'points'数组为空，无有效路径点");
    }

    RCLCPP_INFO(rclcpp::get_logger("StraightLine"),
                "路径解析成功：共%ld个点，坐标系=%s，文件=%s",
                path.poses.size(), path.header.frame_id.c_str(),
                file_path.c_str());

    // 10. 解析 polygon_with_holes（可选字段）
    pwh.outer.vertices.clear();
    pwh.holes.clear();
    if (root["polygon_with_holes"]) {
      YAML::Node pwh_node = root["polygon_with_holes"];
      // outer
      if (pwh_node["outer"] && pwh_node["outer"].IsSequence()) {
        YAML::Node outer_node = pwh_node["outer"];
        for (size_t i = 0; i < outer_node.size(); ++i) {
          YAML::Node v = outer_node[i];
          if (!v["x"] || !v["y"]) {
            throw std::runtime_error("polygon_with_holes.outer 顶点缺少 x/y");
          }
          double ox = v["x"].as<double>();
          double oy = v["y"].as<double>();
          pwh.outer.vertices.emplace_back(Point2D(ox, oy));
        }
      }
      // holes
      if (pwh_node["holes"] && pwh_node["holes"].IsSequence()) {
        YAML::Node holes_node = pwh_node["holes"];
        for (size_t hi = 0; hi < holes_node.size(); ++hi) {
          YAML::Node hole_seq = holes_node[hi];
          if (!hole_seq.IsSequence()) {
            throw std::runtime_error("polygon_with_holes.holes 需为数组的数组");
          }
          Polygon2D hole;
          for (size_t vi = 0; vi < hole_seq.size(); ++vi) {
            YAML::Node v = hole_seq[vi];
            if (!v["x"] || !v["y"]) {
              throw std::runtime_error("polygon_with_holes.holes 顶点缺少 x/y");
            }
            double hx = v["x"].as<double>();
            double hy = v["y"].as<double>();
            hole.vertices.emplace_back(Point2D(hx, hy));
          }
          if (!hole.vertices.empty()) {
            pwh.holes.push_back(hole);
          }
        }
      }
      RCLCPP_INFO(rclcpp::get_logger("StraightLine"),
                  "解析到 PWH：outer=%zu, holes=%zu",
                  pwh.outer.vertices.size(), pwh.holes.size());
    }
    return true;

  } catch (const YAML::Exception& e) {
    // 捕获YAML解析异常（如文件格式错误、数据类型不匹配）
    RCLCPP_ERROR(rclcpp::get_logger("StraightLine"),
                 "YAML解析错误：%s，文件=%s", e.what(), file_path.c_str());
    return false;
  } catch (const std::exception& e) {
    // 捕获自定义异常（如文件无法打开、字段缺失）
    RCLCPP_ERROR(rclcpp::get_logger("StraightLine"),
                 "路径读取错误：%s，文件=%s", e.what(), file_path.c_str());
    return false;
  }
}

bool SweepNavActionServer::pointsToPath(const std::vector<Point2D> & points, nav_msgs::msg::Path & path,
    const std::string& frame_id) {
  path.header.frame_id = frame_id;
  path.header.stamp = this->now();
  path.poses.clear();
  if (points.size() < 2) {
    return false;
  }
  for (size_t i = 0; i < points.size(); i++) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position.x = points[i].x;
    pose.pose.position.y = points[i].y;
    pose.pose.position.z = 0.0;
    if (i < points.size() - 1) {
      setOrientationFromPoints(points[i], points[i+1], pose.pose.orientation);
    } else {
      setOrientationFromPoints(points[i-1], points[i], pose.pose.orientation);
    }
    path.poses.push_back(pose);
  }
  return true;
}

double SweepNavActionServer::distanceBetweenPoses(const geometry_msgs::msg::PoseStamped & p1,
    const geometry_msgs::msg::PoseStamped & p2) {
  double dx = p1.pose.position.x - p2.pose.position.x;
  double dy = p1.pose.position.y - p2.pose.position.y;
  return std::sqrt(dx*dx + dy*dy);
}

double SweepNavActionServer::distanceSquaredBetweenPoses(const geometry_msgs::msg::PoseStamped & p1,
    const geometry_msgs::msg::PoseStamped & p2) {
  double dx = p1.pose.position.x - p2.pose.position.x;
  double dy = p1.pose.position.y - p2.pose.position.y;
  return dx*dx + dy*dy;
}

bool SweepNavActionServer::calRemainTime(const nav_msgs::msg::Path& path, const std::vector<double>& curvatures,
    const double max_speed, const double min_speed, std::vector<double>& remain_times) {
  if (path.poses.empty() || curvatures.empty() || path.poses.size() != curvatures.size()) {
    return false;
  }
  remain_times.clear();
  double total_time = 0.0;
  for (size_t i = path.poses.size() - 1; i > 0; i--) {
    double distance = distanceBetweenPoses(path.poses[i], path.poses[i-1]);
    double curvature = curvatures[i];
    double speed = std::min(max_speed, std::max(min_speed, 0.5 / std::sqrt(std::max(0.001, curvature))));
    double time = distance / speed;
    total_time += time;
    remain_times.insert(remain_times.begin(), total_time);
  }
  remain_times.insert(remain_times.begin(), total_time);
  return true;
}

void SweepNavActionServer::setOrientationFromPoints(const Point2D& p1, const Point2D& p2,
    geometry_msgs::msg::Quaternion& quat) {
  double dx = p2.x - p1.x;
  double dy = p2.y - p1.y;
  double yaw = std::atan2(dy, dx);
  tf2::Quaternion tf_quat;
  tf_quat.setRPY(0, 0, yaw);
  quat = tf2::toMsg(tf_quat);
}

bool SweepNavActionServer::saveIndexToYaml(const std::string& file_path, const size_t& cur_index) {
  try {
    YAML::Node config;
    config["current_index"] = cur_index;
    std::ofstream file(file_path);
    file << config;
    file.close();
    return true;
  } catch (const YAML::Exception& e) {
    RCLCPP_ERROR(get_logger(), "Error saving index to YAML: %s", e.what());
    return false;
  }
}

bool SweepNavActionServer::readIndexFromYaml(const std::string& file_path, size_t& cur_index) {
  try {
    YAML::Node config = YAML::LoadFile(file_path);
    cur_index = config["current_index"].as<size_t>();
    return true;
  } catch (const YAML::Exception& e) {
    RCLCPP_ERROR(get_logger(), "Error reading index from YAML: %s", e.what());
    return false;
  }
}

bool SweepNavActionServer::calculatePathSimilarity(const nav_msgs::msg::Path& obstacle_path,
                                                      const nav_msgs::msg::Path& original_path,
                                                      size_t start_index,
                                                      size_t end_index) {
  double obstacle_path_length = 0.0;
  for (size_t i = 1; i < obstacle_path.poses.size(); ++i) {
    obstacle_path_length += distanceBetweenPoses(obstacle_path.poses[i-1], obstacle_path.poses[i]);
  }

  double original_path_length = 0.0;
  for (size_t i = start_index; i < end_index; ++i) {
    original_path_length += distanceBetweenPoses(original_path.poses[i], original_path.poses[i+1]);
  }

  RCLCPP_INFO(get_logger(), "Obstacle path length: %.2f, Original path length: %.2f",
              obstacle_path_length, original_path_length);

  double length_ratio = 0.0;
  if (original_path_length > 0) {
    length_ratio = obstacle_path_length / original_path_length;
  }

  bool is_significantly_long = false;
  if (length_ratio > 2.0 || length_ratio < 0.5) {
    is_significantly_long = true;
  }

  return !is_significantly_long;
}

bool SweepNavActionServer::calculatePathSimilarity(const nav_msgs::msg::Path& obstacle_path,
                                                      size_t start_index,
                                                      size_t end_index){
  size_t obstacle_size = obstacle_path.poses.size();
  size_t original_size = end_index > start_index ? end_index - start_index + 1 : 0;
  
  std::cout << "Obstacle path size: " << obstacle_size << ", Original path size: " << original_size << std::endl;
  if(obstacle_size >= 80){ // 当绕障路径过长时，直接认为相似度低(80 * 0.1 = 8m)
    return false;
  }
  if (original_size == 0 || obstacle_size <= 10) { // 小于 1m 的路径差异不认为是显著差异，直接认为相似度高
    return true;
  }
  double size_ratio = static_cast<double>(obstacle_size) / static_cast<double>(original_size);
  bool is_significantly_different = size_ratio > significant_ratio_ || size_ratio < (1.0 / significant_ratio_);
  return !is_significantly_different;
}

}  // namespace sweeper_planner

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(sweeper_planner::SweepNavActionServer)