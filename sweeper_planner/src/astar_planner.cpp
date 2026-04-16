#include "astar_planner/astar_planner.hpp"
#include <cmath>
#include <algorithm>
#include "rclcpp/rclcpp.hpp"

namespace astar_planner {

// -------------------------- 初始化A*规划器 --------------------------
void AStarPlanner::initialize(nav2_costmap_2d::Costmap2D *costmap, 
                              bool allow_unknown, 
                              unsigned char lethal_cost) {
  costmap_ = costmap;
  allow_unknown_ = allow_unknown;
  lethal_cost_ = lethal_cost;

  // 初始化网格尺寸
  grid_width_ = costmap_->getSizeInCellsX();
  grid_height_ = costmap_->getSizeInCellsY();
  grid_.resize(grid_height_);
  for (int y = 0; y < grid_height_; ++y) {
    grid_[y].resize(grid_width_);
    for (int x = 0; x < grid_width_; ++x) {
      grid_[y][x] = std::make_shared<GridNode>(x, y);
    }
  }

  // 【新增】初始化版本号
  current_version_ = 0;

  // 【新增】预计算移动代价
  straight_cost_ = costmap_->getResolution();
  diagonal_cost_ = std::sqrt(2.0) * straight_cost_;

  is_edge_flag_ = false; // 默认不贴边

  RCLCPP_INFO(rclcpp::get_logger("AStarPlanner"), 
              "A* planner initialized: grid size [%d, %d]",
              grid_width_, grid_height_);
}

void AStarPlanner::resetGrid() {
  // 初始化网格尺寸
  grid_width_ = costmap_->getSizeInCellsX();
  grid_height_ = costmap_->getSizeInCellsY();

  straight_cost_ = costmap_->getResolution();
  diagonal_cost_ = std::sqrt(2.0) * straight_cost_;

  grid_.clear();
  grid_.resize(grid_height_);
  for (int y = 0; y < grid_height_; ++y) {
    grid_[y].resize(grid_width_);
    for (int x = 0; x < grid_width_; ++x) {
      grid_[y][x] = std::make_shared<GridNode>(x, y);
    }
  }
  RCLCPP_INFO(rclcpp::get_logger("AStarPlanner"), 
              "Grid reset: new grid size [%d, %d]",
              grid_width_, grid_height_);
}

// -------------------------- 执行A*搜索 --------------------------
AStarStatus AStarPlanner::search(const geometry_msgs::msg::PoseStamped& start, 
                          const geometry_msgs::msg::PoseStamped& goal, 
                          nav_msgs::msg::Path& path) {
  // ===========================================================
  // 优化点 1：清空开放集，但不清空整个网格！
  // ===========================================================
  while (!open_set_.empty()) open_set_.pop();
  
  // 【核心】版本号递增。这使得上一次规划的所有节点“过期”
  current_version_++; 

  // ===========================================================
  // 优化点 2：定义 Lambda 辅助函数：获取节点并按需重置
  // ===========================================================
  auto get_node = [&](int x, int y) -> std::shared_ptr<GridNode> {
    auto node = grid_[y][x];
    // 如果节点的版本号不等于当前版本号，说明它是上一次规划遗留的脏数据
    if (node->version != current_version_) {
      // 仅重置这一个节点
      node->g_score = INFINITY;
      node->h_score = INFINITY;
      node->f_score = INFINITY;
      node->state = GridNode::State::UNVISITED;
      node->parent = nullptr;
      // 更新版本号，标记为“已刷新”
      node->version = current_version_;
    }
    return node;
  };

  // 打印起点和终点的世界坐标（调试用）
  RCLCPP_INFO(rclcpp::get_logger("AStarPlanner"), 
              "A* search started: start [%.2f, %.2f], goal [%.2f, %.2f]",
              start.pose.position.x, start.pose.position.y,
              goal.pose.position.x, goal.pose.position.y);

  // 2. 起点/终点：世界坐标转网格索引
  unsigned int start_x, start_y, goal_x, goal_y;
  if (!costmap_->worldToMap(start.pose.position.x, start.pose.position.y, start_x, start_y)) {
    RCLCPP_ERROR(rclcpp::get_logger("AStarPlanner"), "Start point out of costmap range!");
    return AStarStatus::ERROR_START_OUT_OF_MAP;
  }
  if (!costmap_->worldToMap(goal.pose.position.x, goal.pose.position.y, goal_x, goal_y)) {
    RCLCPP_ERROR(rclcpp::get_logger("AStarPlanner"), "Goal point out of costmap range!");
    return AStarStatus::ERROR_GOAL_OUT_OF_MAP;
  }

  if(start_x == goal_x && start_y == goal_y){
    RCLCPP_INFO(rclcpp::get_logger("AStarPlanner"), "起点和终点在同一位置, 直接返回成功");
    path.header.frame_id = "map";
    path.poses.clear();
    path.poses.push_back(start);
    path.poses.push_back(goal);
    return AStarStatus::SUCCESS;
  }

  // 3. 检查起点/终点合法性
  // 3.1 处理终点
  if (!isNodeValid(goal_x, goal_y)) {
    RCLCPP_WARN(rclcpp::get_logger("AStarPlanner"), 
                "Goal point invalid!, goal_pose: [%.2f, %.2f], cost: %u", 
                goal.pose.position.x, goal.pose.position.y, costmap_->getCost(goal_x, goal_y));
    return AStarStatus::ERROR_GOAL_INVALID;
  }
  // 3.2 处理起点：如果无效，尝试寻找附近的有效点
  unsigned int actual_start_x = start_x;
  unsigned int actual_start_y = start_y;
  
  if (!isNodeValid(start_x, start_y)) {
    RCLCPP_WARN(rclcpp::get_logger("AStarPlanner"), 
      "Detected robot is inside obstacle at cell [%u, %u]. Trying to recover...", start_x, start_y);
      
    // 调用新增的辅助函数，搜索半径设为 0.1 米 (可根据实际机器人大小调整)
    if (!findNearestValidStart(start_x, start_y, actual_start_x, actual_start_y, 0.1)) {
      RCLCPP_ERROR(rclcpp::get_logger("AStarPlanner"), "无法在附近找到合法的起点，规划失败");
      return AStarStatus::ERROR_START_INVALID;
    }
  }

  // 4. 初始化起点节点 (注意：这里使用 actual_start_x/y)
  auto start_node = get_node(actual_start_x, actual_start_y);
  auto goal_node = get_node(goal_x, goal_y);

  // if (!isNodeValid(start_x, start_y)) {
  //   RCLCPP_ERROR(rclcpp::get_logger("AStarPlanner"), "Start point invalid!");
  //   return AStarStatus::ERROR_START_INVALID;
  // }
  // // 4. 初始化起点节点 (使用 get_node)
  // auto start_node = get_node(start_x, start_y);
  // auto goal_node = get_node(goal_x, goal_y);
  
  start_node->g_score = 0.0;
  start_node->h_score = calculateHeuristic(*start_node, *goal_node);
  start_node->f_score = start_node->g_score + start_node->h_score;
  start_node->state = GridNode::State::OPEN;
  open_set_.push(start_node);

  // 5. 8邻域方向
  const std::vector<std::pair<int, int>> neighbors_dir = {
    {0, 1}, {1, 0}, {0, -1}, {-1, 0},
    {1, 1}, {1, -1}, {-1, 1}, {-1, -1}
  };

  // 6. 主循环
  while (!open_set_.empty()) {
    // 6.1 取出 f_score 最小的节点
    auto current_node = open_set_.top();
    open_set_.pop();

    // 【优化】懒惰删除：如果节点已经关闭，说明这是堆里的旧副本，直接跳过
    if (current_node->state == GridNode::State::CLOSED) continue;

    // 6.2 终止条件
    if (current_node == goal_node) {
      retrievePath(current_node, path);
      return AStarStatus::SUCCESS;
    }

    // 6.3 标记为关闭
    current_node->state = GridNode::State::CLOSED;

    // 6.4 遍历邻居
    for (const auto& dir : neighbors_dir) {
      int neighbor_x = current_node->x + dir.first;
      int neighbor_y = current_node->y + dir.second;

      // 6.4.1 合法性检查
      if (!isNodeValid(neighbor_x, neighbor_y)) continue;
      
      // 【修改】使用 get_node 获取邻居
      auto neighbor_node = get_node(neighbor_x, neighbor_y);
      
      if (neighbor_node->state == GridNode::State::CLOSED) continue;

      // 6.4.2 计算代价 (使用预计算的 straight_cost_ 和 diagonal_cost_)
      double move_cost = (dir.first != 0 && dir.second != 0) ? diagonal_cost_ : straight_cost_;
      unsigned char cell_cost = costmap_->getCost(neighbor_x, neighbor_y);
      double cell_cost_norm;
      if(is_edge_flag_){
        cell_cost_norm = cell_cost >= 253 ? cell_cost : 0.0; // 贴边模式下，只有253及以上的代价才视为障碍物，其他代价不增加移动代价
      } else {
        // cell_cost_norm = (cell_cost > 0 && cell_cost < 254) ? (static_cast<double>(cell_cost) / 2.0) : 0.0;
        cell_cost_norm = (cell_cost >= 253) ? cell_cost : (static_cast<double>(cell_cost) / 200.0); // 非贴边模式下, 253以下的代价逐渐增加，253及以上的代价视为致命障碍物
      }
      double tentative_g = current_node->g_score + move_cost * (1.0 + cell_cost_norm);

      // 6.4.3 更新邻居
      if (tentative_g < neighbor_node->g_score) {
        neighbor_node->parent = current_node;
        neighbor_node->g_score = tentative_g;
        neighbor_node->h_score = calculateHeuristic(*neighbor_node, *goal_node);
        neighbor_node->f_score = neighbor_node->g_score + neighbor_node->h_score;

        // 6.4.4 加入开放集
        if (neighbor_node->state != GridNode::State::OPEN) {
          neighbor_node->state = GridNode::State::OPEN;
          open_set_.push(neighbor_node);
        }
      }
    }
  }

  RCLCPP_WARN(rclcpp::get_logger("AStarPlanner"), "No path found!");
  return AStarStatus::ERROR_NO_PATH_FOUND;
}

// -------------------------- 【新增】辅助函数：寻找最近有效起点 --------------------------
// 输入：当前无效的 (start_x, start_y)
// 输出：如果找到，通过 (valid_x, valid_y) 返回新坐标，并返回 true
bool AStarPlanner::findNearestValidStart(unsigned int start_x, unsigned int start_y,
                                          unsigned int & valid_x, unsigned int & valid_y,
                                          double search_radius_meters) {
  // 1. 将搜索半径从米转换为网格单元格数
  double resolution = costmap_->getResolution();
  int radius_cells = static_cast<int>(std::ceil(search_radius_meters / resolution));
  
  // 2. 从半径 1 开始向外环形搜索 (BFS 思想)
  for (int r = 1; r <= radius_cells; ++r) {
    // 遍历正方形环的上边和下边 (y 方向偏移)
    for (int dx = -r; dx <= r; ++dx) {
      int check_x = static_cast<int>(start_x) + dx;
      
      // 检查上边 (y + r)
      int check_y_up = static_cast<int>(start_y) + r;
      if (isNodeValid(check_x, check_y_up)) {
        valid_x = check_x;
        valid_y = check_y_up;
        RCLCPP_WARN(rclcpp::get_logger("AStarPlanner"),
          "Start is in obstacle! Found valid start nearby at cell [%u, %u]", valid_x, valid_y);
        return true;
      }
      
      // 检查下边 (y - r)，如果 r != 0 (避免重复检查)
      if (r != 0) {
        int check_y_down = static_cast<int>(start_y) - r;
        if (isNodeValid(check_x, check_y_down)) {
          valid_x = check_x;
          valid_y = check_y_down;
          RCLCPP_WARN(rclcpp::get_logger("AStarPlanner"),
            "Start is in obstacle! Found valid start nearby at cell [%u, %u]", valid_x, valid_y);
          return true;
        }
      }
    }
    
    // 遍历正方形环的左边和右边 (x 方向偏移，注意角落已被上面检查过，所以 dy 从 -r+1 到 r-1)
    for (int dy = -r + 1; dy <= r - 1; ++dy) {
      int check_y = static_cast<int>(start_y) + dy;
      
      // 检查右边 (x + r)
      int check_x_right = static_cast<int>(start_x) + r;
      if (isNodeValid(check_x_right, check_y)) {
        valid_x = check_x_right;
        valid_y = check_y;
        RCLCPP_WARN(rclcpp::get_logger("AStarPlanner"),
          "Start is in obstacle! Found valid start nearby at cell [%u, %u]", valid_x, valid_y);
        return true;
      }
      
      // 检查左边 (x - r)
      int check_x_left = static_cast<int>(start_x) - r;
      if (isNodeValid(check_x_left, check_y)) {
        valid_x = check_x_left;
        valid_y = check_y;
        RCLCPP_WARN(rclcpp::get_logger("AStarPlanner"),
          "Start is in obstacle! Found valid start nearby at cell [%u, %u]", valid_x, valid_y);
        return true;
      }
    }
  }
  
  RCLCPP_ERROR(rclcpp::get_logger("AStarPlanner"), 
    "Start is in obstacle and no valid neighbor found within %.2f meters!", search_radius_meters);
  return false;
}

// -------------------------- 辅助函数：启发式 (改为 Octile) --------------------------
double AStarPlanner::calculateHeuristic(const GridNode& node, const GridNode& goal_node) {
  double dx = std::abs(static_cast<double>(node.x - goal_node.x));
  double dy = std::abs(static_cast<double>(node.y - goal_node.y));
  double D = straight_cost_;
  double D2 = diagonal_cost_;
  
  // Octile 距离，比纯欧氏更适合 8 连通网格
  return D * (dx + dy) + (D2 - 2 * D) * std::min(dx, dy);
}

// -------------------------- 辅助函数：节点合法性 --------------------------
bool AStarPlanner::isNodeValid(int x, int y) {
  if (x < 0 || x >= grid_width_ || y < 0 || y >= grid_height_) return false;
  unsigned char cost = costmap_->getCost(x, y);
  if (cost >= lethal_cost_) return false;
  if (!allow_unknown_ && cost == nav2_costmap_2d::NO_INFORMATION) return false;
  return true;
}

// -------------------------- 辅助函数：回溯路径 --------------------------
void AStarPlanner::retrievePath(const std::shared_ptr<GridNode>& goal_node, nav_msgs::msg::Path& path) {
  path.poses.clear();
  auto current_node = goal_node;

  std::vector<geometry_msgs::msg::PoseStamped> temp_poses;
  temp_poses.reserve(grid_width_ + grid_height_);

  while (current_node != nullptr) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "map";
    costmap_->mapToWorld(current_node->x, current_node->y, pose.pose.position.x, pose.pose.position.y);
    pose.pose.position.z = 0.0;
    pose.pose.orientation.w = 1.0;
    temp_poses.push_back(pose);
    current_node = current_node->parent;
  }

  std::reverse(temp_poses.begin(), temp_poses.end());
  path.poses = temp_poses;
  path.header.frame_id = "map";
  path.header.stamp = rclcpp::Clock().now();
}

}  // namespace astar_planner

// #include "astar_planner/astar_planner.hpp"
// #include <cmath>
// #include <algorithm>
// #include "rclcpp/rclcpp.hpp"

// namespace astar_planner {

// // -------------------------- 初始化A*规划器 --------------------------
// void AStarPlanner::initialize(nav2_costmap_2d::Costmap2D *costmap, 
//                               bool allow_unknown, 
//                               unsigned char lethal_cost) {
//   costmap_ = costmap;
//   allow_unknown_ = allow_unknown;
//   lethal_cost_ = lethal_cost;

//   // 初始化网格尺寸（从代价地图获取）
//   grid_width_ = costmap_->getSizeInCellsX();
//   grid_height_ = costmap_->getSizeInCellsY();
//   grid_.resize(grid_height_);
//   for (int y = 0; y < grid_height_; ++y) {
//     grid_[y].resize(grid_width_);
//     for (int x = 0; x < grid_width_; ++x) {
//       grid_[y][x] = std::make_shared<GridNode>(x, y);
//     }
//   }
//   RCLCPP_INFO(rclcpp::get_logger("AStarPlanner"), 
//               "A* planner initialized: grid size [%d, %d], resolution %.2fm",
//               grid_width_, grid_height_, costmap_->getResolution());
// }

// // -------------------------- 执行A*搜索 --------------------------
// bool AStarPlanner::search(const geometry_msgs::msg::PoseStamped& start, 
//                           const geometry_msgs::msg::PoseStamped& goal, 
//                           nav_msgs::msg::Path& path) {
//   // 1. 重置规划器状态（清空开放集、重置节点）
//   while (!open_set_.empty()) open_set_.pop();
//   for (int y = 0; y < grid_height_; ++y) {
//     for (int x = 0; x < grid_width_; ++x) {
//       grid_[y][x]->g_score = INFINITY;
//       grid_[y][x]->h_score = INFINITY;
//       grid_[y][x]->f_score = INFINITY;
//       grid_[y][x]->state = GridNode::State::UNVISITED;
//       grid_[y][x]->parent = nullptr;
//     }
//   }

//   // 2. 起点/终点：世界坐标转网格索引
//   unsigned int start_x, start_y, goal_x, goal_y;
//   if (!costmap_->worldToMap(start.pose.position.x, start.pose.position.y, start_x, start_y)) {
//     RCLCPP_ERROR(rclcpp::get_logger("AStarPlanner"), "Start point out of costmap range!");
//     return false;
//   }
//   if (!costmap_->worldToMap(goal.pose.position.x, goal.pose.position.y, goal_x, goal_y)) {
//     RCLCPP_ERROR(rclcpp::get_logger("AStarPlanner"), "Goal point out of costmap range!");
//     return false;
//   }

//   // 3. 检查起点/终点是否合法（非障碍物）
//   // if (!isNodeValid(start_x, start_y)) {
//   //   RCLCPP_ERROR(rclcpp::get_logger("AStarPlanner"), "Start point is occupied/unknown!");
//   //   return false;
//   // }
//   if (!isNodeValid(goal_x, goal_y)) {
//     RCLCPP_ERROR(rclcpp::get_logger("AStarPlanner"), "Goal point is occupied/unknown!");
//     return false;
//   }

//   // 清除起点周围代价
//   for (int dx = -1; dx <= 1; ++dx) {
//     for (int dy = -1; dy <= 1; ++dy) {
//       int nx = start_x + dx;
//       int ny = start_y + dy;
//       if (nx >= 0 && nx < grid_width_ && ny >= 0 && ny < grid_height_) {
//         costmap_->setCost(nx, ny, nav2_costmap_2d::FREE_SPACE);
//       }
//     }
//   }

//   // 4. 初始化起点节点
//   auto start_node = grid_[start_y][start_x];
//   auto goal_node = grid_[goal_y][goal_x];
//   start_node->g_score = 0.0;
//   start_node->h_score = calculateHeuristic(*start_node, *goal_node);
//   start_node->f_score = start_node->g_score + start_node->h_score;
//   start_node->state = GridNode::State::OPEN;
//   open_set_.push(start_node);

//   // 5. 8邻域方向（上下左右+四个对角线，对应移动方向）
//   const std::vector<std::pair<int, int>> neighbors_dir = {
//     {0, 1}, {1, 0}, {0, -1}, {-1, 0},  // 4邻域
//     {1, 1}, {1, -1}, {-1, 1}, {-1, -1}  // 对角线
//   };
//   const double diagonal_cost = std::sqrt(2.0) * costmap_->getResolution();  // 对角线移动代价（√2 * 分辨率）
//   const double straight_cost = costmap_->getResolution();                   // 直线移动代价（分辨率）

//   // 6. 主循环：处理开放集
//   while (!open_set_.empty()) {
//     // 6.1 取出f_score最小的节点（开放集顶部）
//     auto current_node = open_set_.top();
//     open_set_.pop();

//     // 6.2 终止条件：当前节点是终点 → 回溯路径
//     if (current_node == goal_node) {
//       retrievePath(current_node, path);
//       return true;
//     }

//     // 6.3 标记当前节点为关闭集（已处理）
//     if (current_node->state == GridNode::State::CLOSED) continue;
//     current_node->state = GridNode::State::CLOSED;

//     // 6.4 遍历所有邻居节点
//     for (const auto& dir : neighbors_dir) {
//       int neighbor_x = current_node->x + dir.first;
//       int neighbor_y = current_node->y + dir.second;

//       // 6.4.1 检查邻居节点合法性
//       if (!isNodeValid(neighbor_x, neighbor_y)) continue;
//       auto neighbor_node = grid_[neighbor_y][neighbor_x];
//       if (neighbor_node->state == GridNode::State::CLOSED) continue;

//       // 6.4.2 计算从当前节点到邻居的移动代价（直线/对角线）
//       double move_cost = (dir.first != 0 && dir.second != 0) ? diagonal_cost : straight_cost;
//       // 叠加邻居节点的代价（代价地图的通行成本，归一化到0~1）
//       unsigned char cell_cost = costmap_->getCost(neighbor_x, neighbor_y);
//       // double cell_cost_norm = (cell_cost > 0) ? (static_cast<double>(cell_cost) / 255.0) : 0.0;
//       double cell_cost_norm = (cell_cost > 0 && cell_cost < 254) ? (static_cast<double>(cell_cost) / 10.0) : 0.0; 
//       double tentative_g = current_node->g_score + move_cost * (1.0 + cell_cost_norm);

//       // 6.4.3 更新邻居节点代价（若当前路径更优）
//       if (tentative_g < neighbor_node->g_score) {
//         neighbor_node->parent = current_node;
//         neighbor_node->g_score = tentative_g;
//         neighbor_node->h_score = calculateHeuristic(*neighbor_node, *goal_node);
//         neighbor_node->f_score = neighbor_node->g_score + neighbor_node->h_score;

//         // 6.4.4 将邻居节点加入开放集（若未加入）
//         if (neighbor_node->state != GridNode::State::OPEN) {
//           neighbor_node->state = GridNode::State::OPEN;
//           open_set_.push(neighbor_node);
//         }
//       }
//     }
//   }

//   // 7. 开放集为空但未找到终点 → 路径不可达
//   RCLCPP_WARN(rclcpp::get_logger("AStarPlanner"), "No path found from start to goal!");
//   return false;
// }

// // -------------------------- 辅助函数实现 --------------------------
// double AStarPlanner::calculateHeuristic(const GridNode& node, const GridNode& goal_node) {
//   // 欧氏距离，乘以分辨率转换为世界距离
//   double dx = (node.x - goal_node.x) * costmap_->getResolution();
//   double dy = (node.y - goal_node.y) * costmap_->getResolution();
//   return std::sqrt(dx * dx + dy * dy);
// }

// bool AStarPlanner::isNodeValid(int x, int y) {
//   // 1. 检查网格范围
//   if (x < 0 || x >= grid_width_ || y < 0 || y >= grid_height_) return false;
//   // 2. 检查代价（是否为障碍物/未知区域）
//   unsigned char cost = costmap_->getCost(x, y);
//   if (cost >= lethal_cost_) return false;  // 致命障碍物
//   if (!allow_unknown_ && cost == nav2_costmap_2d::NO_INFORMATION) return false;  // 未知区域不允许通行
//   return true;
// }

// void AStarPlanner::retrievePath(const std::shared_ptr<GridNode>& goal_node, nav_msgs::msg::Path& path) {
//   path.poses.clear();
//   auto current_node = goal_node;

//   // 1. 从终点回溯到起点（逆序）
//   std::vector<geometry_msgs::msg::PoseStamped> temp_poses;
//   while (current_node != nullptr) {
//     geometry_msgs::msg::PoseStamped pose;
//     pose.header.frame_id = "map";  // 需与代价地图的坐标系一致
//     costmap_->mapToWorld(current_node->x, current_node->y, pose.pose.position.x, pose.pose.position.y);
//     pose.pose.position.z = 0.0;  // 2D规划，z轴设为0
//     // 姿态可后续通过路径平滑优化（如方向沿路径切线）
//     pose.pose.orientation.w = 1.0;  // 默认姿态（无旋转）
//     temp_poses.push_back(pose);
//     current_node = current_node->parent;
//   }

//   // 2. 逆序转为起点→终点的路径
//   std::reverse(temp_poses.begin(), temp_poses.end());
//   path.poses = temp_poses;
//   path.header.frame_id = "map";
//   path.header.stamp = rclcpp::Clock().now();

//   RCLCPP_INFO(rclcpp::get_logger("AStarPlanner"), "Path found: %lu waypoints", path.poses.size());
// }

// }  // namespace astar_planner