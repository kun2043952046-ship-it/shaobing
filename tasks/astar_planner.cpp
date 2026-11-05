#include "astar_planner.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <limits>
#include <queue>
#include <string>
#include <utility>
#include <vector>

#include "sensor_msgs/point_cloud2_iterator.hpp"

#include "ros_pc_utils.hpp"

// 同层类 (互相调用需要完整定义)
#include "astar_planner.hpp"
#include "chase.hpp"
#include "cloud_pipeline.hpp"
#include "debug_log.hpp"
#include "dynamic_split.hpp"
#include "hold_point.hpp"
#include "map_io.hpp"
#include "map_render.hpp"
#include "motion_control.hpp"
#include "pose_correction.hpp"

namespace nav::tasks
{

// 过渡期: 原代码直接调用纯函数, 这里引入 tools 命名空间避免逐处限定
using namespace nav::tools;

AstarPlanner::AstarPlanner(State & s_, rclcpp::Logger logger_, rclcpp::Clock::SharedPtr clock_)
: s_(s_),
  logger_(std::move(logger_)),
  clock_(std::move(clock_))
{
}


void AstarPlanner::buildMergedOccupancy( const Config & config, int width, int height, std::vector<uint8_t> & occupancy)
{    const std::size_t grid_size =
      static_cast<std::size_t>(width) * static_cast<std::size_t>(height);

    occupancy.assign(grid_size, 0);

    std::deque<TimedCloud> history_copy;
    std::vector<Point> dynamic_copy;

    {
      std::lock_guard<std::mutex> lock(s_.cloud_mutex_);
      history_copy = s_.history_;
      dynamic_copy = s_.latest_dynamic_obstacles_;
    }

    // 历史累计栅格: 与 renderHistoryPgm 同一套判定 (命中帧数 >= history_min_hits)
    {
      std::vector<uint8_t> history_occ(grid_size, 0);
      std::vector<uint8_t> hit_counts(grid_size, 0);
      std::size_t filtered_points = 0;

      for (const auto & timed_cloud : history_copy) {
        accumulateCloud(
          *timed_cloud.points, config, width, height, history_occ,
          filtered_points, &hit_counts);
      }

      const uint8_t min_hits = static_cast<uint8_t>(
        std::min(255, std::max(1, config.history_min_hits)));

      for (std::size_t i = 0; i < grid_size; ++i) {
        if (hit_counts[i] >= min_hits) {
          occupancy[i] = 1;
        }
      }
    }

    // 绿色动态障碍栅格: 与 renderDynamicObstaclePgm 同一套 (投影 + 膨胀)
    if (!dynamic_copy.empty()) {
      std::vector<uint8_t> dyn_occ(grid_size, 0);
      std::size_t filtered_points = 0;

      accumulateCloud(
        dynamic_copy, config, width, height, dyn_occ, filtered_points);
      applyDilate(config, width, height, dyn_occ, filtered_points);

      for (std::size_t i = 0; i < grid_size; ++i) {
        if (dyn_occ[i] != 0) {
          occupancy[i] = 1;
        }
      }
    }

    // 车体自身位置不应有障碍: 与其它渲染一致的方框扣除, 避免"自己挡自己"
    clearVehicleFootprint(occupancy, config, width, height, s_.footprint(config));
    // 职责: 合并占据栅格 = 历史累计 ∪ 动态障碍(同一 accumulateCloud/applyDilate 口径), 再扣车体方框; A* / 占点 / 追击共用
  }

bool AstarPlanner::planAstarPath( const Config & config, int width, int height, double odom_x, double odom_y, double odom_yaw, std::vector<Point> & path)
{    path.clear();

    if (!s_.astar_enabled_ || !s_.goal_received_) {
      return false;
    }

    // 车体中心 (由雷达位姿 + 外参反推, 与 computeFollowCommand 步骤 0 同式)
    const double cos_yaw = std::cos(odom_yaw);
    const double sin_yaw = std::sin(odom_yaw);
    const double base_x = odom_x -
      (cos_yaw * s_.motion_base_to_lidar_x_ - sin_yaw * s_.motion_base_to_lidar_y_);
    const double base_y = odom_y -
      (sin_yaw * s_.motion_base_to_lidar_x_ + cos_yaw * s_.motion_base_to_lidar_y_);

    return planAstarToGoal(
      config, width, height, base_x, base_y,
      static_cast<double>(s_.goal_x_), static_cast<double>(s_.goal_y_), path);
    // 职责: A* 入口: 把雷达位姿反推为车体中心, 以 Web 目标 s_.goal_x_/s_.goal_y_ 为终点调用 planAstarToGoal
  }

bool AstarPlanner::planAstarToGoal( const Config & config, int width, int height, double base_x, double base_y, double goal_wx, double goal_wy, std::vector<Point> & path)
{    path.clear();

    if (!s_.astar_enabled_) {
      return false;
    }

    const double resolution = config.resolution;
    if (resolution <= 0.0) {
      return false;
    }

    // 网格坐标换算 (与 accumulateCloud / 地图渲染一致: 越界视为地图外)
    const auto world_to_cell = [&](double wx, double wy, int & ix, int & iy)
      {
        ix = static_cast<int>(std::floor((wx - config.xmin) / resolution));
        iy = static_cast<int>(std::floor((wy - config.ymin) / resolution));
      };

    int sx = 0;
    int sy = 0;
    int gx = 0;
    int gy = 0;
    world_to_cell(base_x, base_y, sx, sy);
    world_to_cell(goal_wx, goal_wy, gx, gy);

    // 起点/终点越界: 无法规划 (终点在地图外 -> 返回 false, 调用方停车重试)
    if (sx < 0 || sx >= width || sy < 0 || sy >= height ||
      gx < 0 || gx >= width || gy < 0 || gy >= height)
    {
      return false;
    }

    const std::size_t grid_size =
      static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
    const auto index_of = [&](int ix, int iy) -> std::size_t
      {
        return static_cast<std::size_t>(iy) *
               static_cast<std::size_t>(width) +
               static_cast<std::size_t>(ix);
      };

    // -------- 1) 合并占据栅格 + 障碍膨胀 --------
    std::vector<uint8_t> occupancy;
    buildMergedOccupancy(config, width, height, occupancy);

    std::vector<uint8_t> blocked(grid_size, 0);
    {
      const int inflate_cells = static_cast<int>(
        std::ceil(std::max(0.0, s_.astar_inflate_radius_) / resolution));

      for (int iy = 0; iy < height; ++iy) {
        for (int ix = 0; ix < width; ++ix) {
          if (occupancy[index_of(ix, iy)] == 0) {
            continue;
          }

          const int x0 = std::max(0, ix - inflate_cells);
          const int x1 = std::min(width - 1, ix + inflate_cells);
          const int y0 = std::max(0, iy - inflate_cells);
          const int y1 = std::min(height - 1, iy + inflate_cells);

          for (int jy = y0; jy <= y1; ++jy) {
            for (int jx = x0; jx <= x1; ++jx) {
              blocked[index_of(jx, jy)] = 1;
            }
          }
        }
      }
    }

    // 起点自身所在格即使被膨胀覆盖, 也强制视为可通行:
    //   车正处于障碍内/贴障碍时, 起点格必被 blocked 覆盖, 若不放行则永远无解。
    blocked[index_of(sx, sy)] = 0;

    // 终点若落在(膨胀后)障碍上 (网页点在了障碍/贴墙处), 就近找最接近的可行格,
    //   否则 A* 永远无法抵达终点 -> 兜底失效。以方形环向外搜索, 取最近可行格。
    if (blocked[index_of(gx, gy)] != 0) {
      bool found = false;
      const int max_ring = std::max(width, height);
      int found_gx = gx;
      int found_gy = gy;

      for (int ring = 1; ring <= max_ring && !found; ++ring) {
        double best_d2 = std::numeric_limits<double>::max();

        for (int dy = -ring; dy <= ring; ++dy) {
          for (int dx = -ring; dx <= ring; ++dx) {
            // 只检查该环的边界 (内部已在更小的 ring 检查过)
            if (std::abs(dx) != ring && std::abs(dy) != ring) {
              continue;
            }

            const int nx = gx + dx;
            const int ny = gy + dy;

            if (nx < 0 || nx >= width || ny < 0 || ny >= height) {
              continue;
            }

            if (blocked[index_of(nx, ny)] != 0) {
              continue;
            }

            const double d2 = static_cast<double>(dx) * dx +
              static_cast<double>(dy) * dy;

            if (d2 < best_d2) {
              best_d2 = d2;
              found_gx = nx;
              found_gy = ny;
              found = true;
            }
          }
        }

        if (found) {
          break;
        }
      }

      if (!found) {
        return false;   // 终点被完全封死, 返回 false 由调用方停车重试
      }

      gx = found_gx;
      gy = found_gy;
    }

    // -------- 2) 障碍邻近代价场 (distance to nearest obstacle) --------
    //   多源 BFS: 从所有障碍格出发向四邻扩散, 得到每格到最近障碍的曼哈顿距离,
    //   距离越小代价越高 -> A* 倾向远离障碍的宽阔通路。
    std::vector<float> obstacle_cost(grid_size, 0.0F);
    {
      const float penalty = static_cast<float>(std::max(0.0, s_.astar_obstacle_penalty_));

      if (penalty > 0.0F && s_.astar_cost_reach_ > 0.0) {
        // 代价影响范围 (软性避让范围): 直接由 astar_cost_reach (m) 换算为格数,
        //   该范围内越近障碍代价越高。<= 0 时不产生邻近代价 (纯最短路)。
        const int reach = std::max(
          1, static_cast<int>(
            std::ceil(s_.astar_cost_reach_ / resolution)));

        std::vector<int> dist(grid_size, -1);
        std::vector<int> queue;
        queue.reserve(grid_size);

        for (std::size_t i = 0; i < grid_size; ++i) {
          if (occupancy[i] != 0) {
            dist[i] = 0;
            queue.push_back(static_cast<int>(i));
          }
        }

        for (std::size_t head = 0; head < queue.size(); ++head) {
          const int cur = queue[head];
          const int cx = cur % width;
          const int cy = cur / width;

          if (dist[cur] >= reach) {
            continue;
          }

          const int dx4[4] = {1, -1, 0, 0};
          const int dy4[4] = {0, 0, 1, -1};

          for (int k = 0; k < 4; ++k) {
            const int nx = cx + dx4[k];
            const int ny = cy + dy4[k];

            if (nx < 0 || nx >= width || ny < 0 || ny >= height) {
              continue;
            }

            const int ni = ny * width + nx;
            if (dist[ni] != -1) {
              continue;
            }

            dist[ni] = dist[cur] + 1;
            queue.push_back(ni);
          }
        }

        for (std::size_t i = 0; i < grid_size; ++i) {
          if (dist[i] > 0) {
            // 距离越近代价越高 (线性衰减), 距离 >= reach 时为 0
            const float ratio = 1.0F -
              static_cast<float>(dist[i]) / static_cast<float>(reach);
            obstacle_cost[i] = penalty * std::max(0.0F, ratio);
          }
        }
      }
    }

    // -------- 3) A* 搜索 (八连通) --------
    const double diag = std::sqrt(2.0);
    const auto heuristic = [&](int x, int y) -> double
      {
        const double dx = std::abs(x - gx);
        const double dy = std::abs(y - gy);
        // 八连通可采纳启发式: 对角优先 + 直线补足
        return (dx + dy) + (diag - 2.0) * std::min(dx, dy);
      };

    const double kInf = std::numeric_limits<double>::infinity();
    std::vector<double> g_score(grid_size, kInf);
    std::vector<int> parent(grid_size, -1);
    std::vector<uint8_t> closed(grid_size, 0);

    // 优先队列: (f, index); std::greater 使其成为最小堆
    using QueueItem = std::pair<double, int>;
    std::priority_queue<QueueItem, std::vector<QueueItem>, std::greater<QueueItem>>
      open;

    const int start = sy * width + sx;
    g_score[start] = 0.0;
    open.push({heuristic(sx, sy), start});

    const int dx8[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    const int dy8[8] = {0, 0, 1, -1, 1, -1, 1, -1};

    int goal_index = -1;

    while (!open.empty()) {
      const QueueItem top = open.top();
      open.pop();
      const int cur = top.second;

      if (closed[cur] != 0) {
        continue;   // 已扩展过 (惰性删除)
      }
      closed[cur] = 1;

      if (cur == gy * width + gx) {
        goal_index = cur;
        break;
      }

      const int cx = cur % width;
      const int cy = cur / width;

      for (int k = 0; k < 8; ++k) {
        const int nx = cx + dx8[k];
        const int ny = cy + dy8[k];

        if (nx < 0 || nx >= width || ny < 0 || ny >= height) {
          continue;
        }

        if (blocked[index_of(nx, ny)] != 0) {
          continue;
        }

        // 对角移动时禁止穿越两个相邻障碍格构成的墙角 (防穿墙)
        if (dx8[k] != 0 && dy8[k] != 0) {
          if (blocked[index_of(cx + dx8[k], cy)] != 0 ||
            blocked[index_of(cx, cy + dy8[k])] != 0)
          {
            continue;
          }
        }

        const int ni = index_of(nx, ny);
        const double step_cost = (dx8[k] != 0 && dy8[k] != 0) ? diag : 1.0;
        // 障碍邻近代价: 栅格距离单位, 与 step_cost 同量纲
        const double penalized = step_cost +
          static_cast<double>(obstacle_cost[ni]);
        const double tentative = g_score[cur] + penalized;

        if (tentative < g_score[ni]) {
          g_score[ni] = tentative;
          parent[ni] = cur;
          open.push({tentative + heuristic(nx, ny), ni});
        }
      }
    }

    if (goal_index < 0) {
      return false;   // 终点不可达
    }

    // -------- 4) 回溯路径 (栅格索引 -> 世界坐标) --------
    std::vector<Point> cells;
    for (int cur = goal_index; cur != -1; cur = parent[cur]) {
      const int cx = cur % width;
      const int cy = cur / width;
      cells.push_back(
        Point{
          static_cast<float>(config.xmin + (cx + 0.5) * resolution),
          static_cast<float>(config.ymin + (cy + 0.5) * resolution),
          0.0F});
    }
    std::reverse(cells.begin(), cells.end());

    // 起点格用真实车体中心替换 (栅格中心与车体中心可能有半格偏差)
    cells.front() = Point{
      static_cast<float>(base_x), static_cast<float>(base_y), 0.0F};

    // -------- 5) 弧长抽稀 --------
    const double spacing = s_.astar_path_spacing_;
    if (spacing > 0.0 && cells.size() > 2) {
      path.push_back(cells.front());
      double acc = 0.0;

      for (std::size_t i = 1; i < cells.size(); ++i) {
        acc += std::hypot(
          cells[i].x - cells[i - 1].x, cells[i].y - cells[i - 1].y);

        const bool is_last = (i + 1 == cells.size());
        if (acc >= spacing || is_last) {
          path.push_back(cells[i]);
          acc = 0.0;
        }
      }
    } else {
      path = cells;
    }

    return path.size() >= 2;
    // 职责: A* 核心: 建图 -> 膨胀 -> 障碍代价场 -> 八连通搜索 -> 回溯 -> 弧长抽稀
  }

bool AstarPlanner::getAstarPath( const Config & config, int width, int height, double odom_x, double odom_y, double odom_yaw, std::vector<Point> & path)
{    // 车体中心 (与 planAstarPath / computeFollowCommand 同式)
    const double cos_yaw = std::cos(odom_yaw);
    const double sin_yaw = std::sin(odom_yaw);
    const double base_x = odom_x -
      (cos_yaw * s_.motion_base_to_lidar_x_ - sin_yaw * s_.motion_base_to_lidar_y_);
    const double base_y = odom_y -
      (sin_yaw * s_.motion_base_to_lidar_x_ + cos_yaw * s_.motion_base_to_lidar_y_);

    bool need_replan = !s_.astar_cache_valid_;

    if (s_.astar_cache_valid_) {
      if (s_.astar_replan_interval_ > 0.0) {
        const double age = (clock_->now() - s_.astar_last_plan_time_).seconds();
        const double moved = std::hypot(
          base_x - s_.astar_last_plan_x_, base_y - s_.astar_last_plan_y_);

        if (age >= s_.astar_replan_interval_ ||
          moved >= std::max(0.0, s_.astar_replan_move_dist_))
        {
          need_replan = true;
        }
      } else {
        need_replan = true;   // 不限频: 每帧重算
      }
    }

    if (need_replan) {
      std::vector<Point> fresh;
      if (planAstarPath(
          config, width, height, odom_x, odom_y, odom_yaw, fresh))
      {
        s_.astar_cached_path_ = fresh;
        s_.astar_cache_valid_ = true;
      } else {
        s_.astar_cached_path_.clear();
        s_.astar_cache_valid_ = false;
      }
      s_.astar_last_plan_time_ = clock_->now();
      s_.astar_last_plan_x_ = base_x;
      s_.astar_last_plan_y_ = base_y;
    }

    if (!s_.astar_cache_valid_) {
      return false;
    }

    path = s_.astar_cached_path_;
    return path.size() >= 2;
    // 职责: 带限频的规划入口: 按时间或位移判断是否重规划, 否则复用缓存
  }


}  // namespace nav::tasks
