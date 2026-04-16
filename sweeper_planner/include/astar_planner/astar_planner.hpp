#ifndef ASTAR_PLANNER_HPP
#define ASTAR_PLANNER_HPP

#include <vector>
#include <queue>
#include <memory>
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

const double EPSILON = 1e-6;

namespace astar_planner {

// 1. 定义网格节点结构
struct GridNode {
  int x, y;
  double g_score, h_score, f_score;
  enum class State { UNVISITED, OPEN, CLOSED } state;
  std::shared_ptr<GridNode> parent;

  // 【新增】时间戳：标记该节点最后一次被“激活”的版本
  int version; 

  GridNode(int x, int y) : x(x), y(y), 
                            g_score(INFINITY), h_score(INFINITY), f_score(INFINITY),
                            state(State::UNVISITED), parent(nullptr),
                            version(0) {} // 初始化 version 为 0
};

// 2. 定义优先队列比较器（最小堆）
struct CompareGridNode {
  bool operator()(const std::shared_ptr<GridNode>& a, const std::shared_ptr<GridNode>& b) {
    return a->f_score > b->f_score;
  }
};

enum class AStarStatus {
  SUCCESS = 0,            // 成功
  ERROR_START_OUT_OF_MAP, // 起点越出地图
  ERROR_GOAL_OUT_OF_MAP,   // 终点越出地图
  ERROR_START_INVALID,    // 起点在障碍物中，且无法恢复
  ERROR_GOAL_INVALID,      // 终点在障碍物中
  ERROR_NO_PATH_FOUND,     // 无路径可达
  ERROR_UNKNOWN            // 未知错误
};

class AStarPlanner {
public:
  AStarPlanner() = default;
  ~AStarPlanner() = default;

  void initialize(nav2_costmap_2d::Costmap2D *costmap, 
                  bool allow_unknown, 
                  unsigned char lethal_cost = 254);
  
  void resetGrid(); // 重置网格状态
  void setCostmap(nav2_costmap_2d::Costmap2D* costmap){ costmap_ = costmap; }

   AStarStatus search(const geometry_msgs::msg::PoseStamped& start, 
              const geometry_msgs::msg::PoseStamped& goal, 
              nav_msgs::msg::Path& path);

    void setEdgeFlag(bool is_edge) {
      is_edge_flag_ = is_edge;
    }

    // 为所有路径点的方向设置为指向下一个点的朝向（最后一个点保持与前一个点相同的朝向）
    void resetPathOrientations(nav_msgs::msg::Path& path){
      if(path.poses.size() < 2) return;

      for(size_t i = 0; i < path.poses.size() - 1; ++i){
        auto& current_pose = path.poses[i].pose;
        auto& next_pose = path.poses[i + 1].pose;

        const double dx = next_pose.position.x - current_pose.position.x;
        const double dy = next_pose.position.y - current_pose.position.y;

        // 处理相邻点重合（防止atan2(0,0)报错）
        if (std::fabs(dx) < EPSILON && std::fabs(dy) < EPSILON) {
          if (i > 0) {
            current_pose.orientation = path.poses[i-1].pose.orientation;
          }
          continue;
        }

        const double yaw = std::atan2(dy, dx);
        tf2::Quaternion q;
        q.setRPY(0.0, 0.0, yaw);
        tf2::convert(q, current_pose.orientation);
      }

      // 最后一个点继承前一个朝向
      path.poses.back().pose.orientation = path.poses[path.poses.size() - 2].pose.orientation;
    }

private:
  double calculateHeuristic(const GridNode& node, const GridNode& goal_node);
  bool isNodeValid(int x, int y);
  void retrievePath(const std::shared_ptr<GridNode>& goal_node, nav_msgs::msg::Path& path);
  bool findNearestValidStart(unsigned int start_x, unsigned int start_y,
                             unsigned int & valid_x, unsigned int & valid_y,
                             double search_radius_meters);
  // 成员变量
  nav2_costmap_2d::Costmap2D *costmap_;
  bool allow_unknown_;
  unsigned char lethal_cost_;
  int grid_width_, grid_height_;
  
  // 网格
  std::vector<std::vector<std::shared_ptr<GridNode>>> grid_;
  
  // 开放集
  using OpenSet = std::priority_queue<
    std::shared_ptr<GridNode>, 
    std::vector<std::shared_ptr<GridNode>>, 
    CompareGridNode
  >;
  OpenSet open_set_;

  // 【新增】全局当前版本号
  int current_version_; 
  
  // 【新增】预计算的移动代价
  double straight_cost_;
  double diagonal_cost_;

  bool is_edge_flag_; // 是否贴边flag
};

}  // namespace astar_planner

#endif  // ASTAR_PLANNER_HPP

// #ifndef ASTAR_PLANNER_HPP_
// #define ASTAR_PLANNER_HPP_

// #include <vector>
// #include <queue>
// #include <memory>
// #include "nav2_costmap_2d/costmap_2d.hpp"
// #include "nav2_costmap_2d/cost_values.hpp"
// #include "geometry_msgs/msg/point.hpp"
// #include "geometry_msgs/msg/pose_stamped.hpp"
// #include "nav_msgs/msg/path.hpp"

// namespace astar_planner {

// // -------------------------- 网格节点数据结构 --------------------------
// struct GridNode {
//   // 节点状态（开放集/关闭集/未处理）
//   enum class State { UNVISITED, OPEN, CLOSED };

//   int x;                  // 网格x索引（列，对应Costmap2D的width方向）
//   int y;                  // 网格y索引（行，对应Costmap2D的height方向）
//   double g_score;         // 起点到当前节点的实际代价
//   double h_score;         // 当前节点到终点的启发式代价（预估）
//   double f_score;         // 综合代价 = g_score + h_score
//   State state;            // 节点状态
//   std::shared_ptr<GridNode> parent;  // 父节点指针（用于回溯路径）

//   // 构造函数
//   GridNode(int x_idx = 0, int y_idx = 0) 
//     : x(x_idx), y(y_idx), g_score(INFINITY), h_score(INFINITY), 
//       f_score(INFINITY), state(State::UNVISITED), parent(nullptr) {}
// };

// // -------------------------- A*算法核心类 --------------------------
// class AStarPlanner {
// public:
//   AStarPlanner() = default;
//   ~AStarPlanner() = default;

//   /**
//    * @brief 初始化A*规划器（传入代价地图适配器）
//    * @param costmap 代价地图
//    * @param allow_unknown 是否允许未知区域通行
//    * @param lethal_cost 致命障碍物代价阈值（超过则视为不可通行）
//    */
//   void initialize(nav2_costmap_2d::Costmap2D *costmap,
//                   bool allow_unknown = false, 
//                   unsigned char lethal_cost = 254);

//   /**
//    * @brief 执行A*搜索
//    * @param start 起点（世界坐标）
//    * @param goal 终点（世界坐标）
//    * @param path 输出路径（世界坐标，nav_msgs::msg::Path）
//    * @return 是否成功找到路径
//    */
//   bool search(const geometry_msgs::msg::PoseStamped& start, 
//               const geometry_msgs::msg::PoseStamped& goal, 
//               nav_msgs::msg::Path& path);

// public:
//   nav2_costmap_2d::Costmap2D * costmap_{};
// private:
//   // -------------------------- 辅助函数 --------------------------
//   /**
//    * @brief 启发式代价计算（欧氏距离，满足A*可采纳性）
//    * @param node 当前节点
//    * @param goal_node 终点节点
//    * @return 启发式代价h_score
//    */
//   double calculateHeuristic(const GridNode& node, const GridNode& goal_node);

//   /**
//    * @brief 检查节点是否合法（在网格范围内、非障碍物、非未知区域）
//    * @param x 节点x索引
//    * @param y 节点y索引
//    * @return 是否合法
//    */
//   bool isNodeValid(int x, int y);

//   /**
//    * @brief 回溯路径（从终点节点通过parent指针回溯到起点）
//    * @param goal_node 终点节点
//    * @param path 输出路径（世界坐标）
//    */
//   void retrievePath(const std::shared_ptr<GridNode>& goal_node, nav_msgs::msg::Path& path);

//   // -------------------------- 成员变量 --------------------------
//   std::vector<std::vector<std::shared_ptr<GridNode>>> grid_;  // 2D网格节点数组
//   int grid_width_;  // 网格宽度（对应Costmap2D的width）
//   int grid_height_; // 网格高度（对应Costmap2D的height）
//   bool allow_unknown_;  // 是否允许未知区域通行
//   unsigned char lethal_cost_;  // 致命障碍物代价阈值（默认253，Nav2标准）
//   // 开放集优先级队列（按f_score升序排列，优先处理最优节点）
//   using NodePtr = std::shared_ptr<GridNode>;
//   struct NodeComparator {
//     bool operator()(const NodePtr& a, const NodePtr& b) const {
//       return a->f_score > b->f_score;  // 小顶堆（f小的优先）
//     }
//   };
//   std::priority_queue<NodePtr, std::vector<NodePtr>, NodeComparator> open_set_;
// };

// }  // namespace astar_planner

// #endif  // ASTAR_PLANNER_HPP_