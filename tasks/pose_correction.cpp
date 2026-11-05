#include "pose_correction.hpp"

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

PoseCorrector::PoseCorrector(State & s_, rclcpp::Logger logger_, rclcpp::Clock::SharedPtr clock_, nav::io::RosPosePublisher & pose_pub_)
: s_(s_),
  logger_(std::move(logger_)),
  clock_(std::move(clock_)),
  pose_pub_(pose_pub_)
{
}


PoseCorrection PoseCorrector::getPoseCorrection()
{    std::lock_guard<std::mutex> lock(s_.pose_correction_mutex_);
    return s_.pose_correction_;
    // 职责: 加锁拷贝当前 map->odom 修正量
  }

void PoseCorrector::setPoseCorrection2D(double x, double y, double yaw)
{    PoseCorrection c;
    const double cs = std::cos(yaw);
    const double sn = std::sin(yaw);
    c.r[0] = cs; c.r[1] = -sn; c.r[2] = 0.0;
    c.r[3] = sn; c.r[4] = cs;  c.r[5] = 0.0;
    c.r[6] = 0.0; c.r[7] = 0.0; c.r[8] = 1.0;
    c.t[0] = x; c.t[1] = y; c.t[2] = 0.0;
    c.valid = true;

    {
      std::lock_guard<std::mutex> lock(s_.pose_correction_mutex_);
      s_.pose_correction_ = c;
    }
    pose_pub_.publishPoseCorrection(c);
    // 职责: (x,y,yaw) -> SE(3) 写入成员并广播
  }

void PoseCorrector::resetPoseCorrection()
{    PoseCorrection c;
    c.valid = true;

    {
      std::lock_guard<std::mutex> lock(s_.pose_correction_mutex_);
      s_.pose_correction_ = c;
    }

    // 本节点是修正量的发布者时, 广播恒等变换让桥接/网页归零;
    //   外部修正模式 (apply_pose_correction=false) 下 /pose_correction 由外部
    //   节点独占发布, 本节点只更新内部状态, 不发消息避免双源打架。
    if (s_.apply_pose_correction_) {
      pose_pub_.publishPoseCorrection(c);
    }
    // 职责: 置恒等修正; 仅 s_.apply_pose_correction_ 为真时广播
  }

bool PoseCorrector::estimatePoseCorrection(const std::vector<Point> & cloud)
{    if (!s_.dynamic_obstacle_enabled_.load()) {
      return false;
    }

    Config config;
    {
      std::lock_guard<std::mutex> lock(s_.config_mutex_);
      config = s_.config_;
    }

    std::vector<uint8_t> baseline;
    {
      std::lock_guard<std::mutex> lock(s_.dynamic_mutex_);
      baseline = s_.static_obstacle_mask_;
    }
    if (baseline.empty()) {
      return false;
    }

    int width = 0;
    int height = 0;
    if (!computeMapSize(config, width, height)) {
      return false;
    }

    std::vector<Point> samples;
    samples.reserve(300);
    const std::size_t stride = std::max<std::size_t>(
      1, cloud.size() / 300);
    for (std::size_t i = 0; i < cloud.size(); i += stride) {
      const auto & point = cloud[i];
      if (std::isfinite(point.x) && std::isfinite(point.y)) {
        samples.push_back(point);
      }
    }
    if (samples.size() < 40) {
      return false;
    }

    // 评分容差掩码 (基准膨胀 + 1 格, 见 buildStaticBaseline); 缺失时退化为基准本身
    std::vector<uint8_t> score_mask;
    {
      std::lock_guard<std::mutex> lock(s_.dynamic_mutex_);
      score_mask = s_.static_obstacle_tolerance_;
    }

    if (score_mask.size() != baseline.size()) {
      score_mask = baseline;
    }

    const int width_i = width;
    const int height_i = height;

    // 单次位姿评分 (命中率): 出界点计入分母(视为未命中), 与原口径一致。
    //   出界点算未命中, 等价于要求整片点云留在栅格内, 从评分上排除
    //   "平移到空旷处得高分"的错误解。
    auto score_at = [&](double x, double y, double yaw, double & out_score) {
        const double c = std::cos(yaw);
        const double s = std::sin(yaw);
        std::size_t hits = 0;
        std::size_t considered = 0;

        for (const auto & point : samples) {
          const double tx = c * point.x - s * point.y + x;
          const double ty = s * point.x + c * point.y + y;
          ++considered;
          const int ix = static_cast<int>(
            std::floor((tx - config.xmin) / config.resolution));
          const int iy = static_cast<int>(
            std::floor((ty - config.ymin) / config.resolution));

          if (ix < 0 || ix >= width_i || iy < 0 || iy >= height_i) {
            continue;
          }

          const std::size_t index =
            static_cast<std::size_t>(iy) *
            static_cast<std::size_t>(width_i) +
            static_cast<std::size_t>(ix);

          if (score_mask[index] != 0) {
            ++hits;
          }
        }

        if (considered < 40) {
          return false;
        }

        out_score = static_cast<double>(hits) /
          static_cast<double>(considered);
        return true;
      };

    // 2D 搜索以上一次修正量的 XY/yaw 为起点
    const PoseCorrection previous_correction = getPoseCorrection();
    const double previous_x = previous_correction.t[0];
    const double previous_y = previous_correction.t[1];
    const double previous_yaw = yawFromMatrix(previous_correction.r);

    const double now_sec = clock_->now().seconds();

    // ---- 全局搜索降级为兜底: 仅当局部搜索连续失败若干帧才触发 ----
    //   原实现每隔 global_period 无条件做 ±15 m/±180° 全搜。稀疏/自相似的基准图上
    //   极易锁到错误的局部极大值, 一旦锁错, 后续局部搜索会围着错值打转 ->
    //   表现为绿色点云持续偏离黑色底图。
    const bool global_period_ok =
      now_sec - s_.pose_correction_last_global_sec_.load() >=
      s_.pose_correction_global_period_sec_;
    const bool global_search =
      global_period_ok &&
      s_.pose_correction_local_fail_count_.load() >=
      s_.pose_correction_global_trigger_fails_;
    const double translation_range = global_search ?
      s_.pose_correction_global_range_m_ : s_.pose_correction_local_range_m_;
    const double translation_step = global_search ? 1.0 : 0.2;
    const double yaw_range = global_search ? M_PI : (15.0 * M_PI / 180.0);
    const double yaw_step = global_search ?
      (15.0 * M_PI / 180.0) : (5.0 * M_PI / 180.0);

    double best_score = -1.0;
    double best_x = previous_x;
    double best_y = previous_y;
    double best_yaw = previous_yaw;

    // ---- 粗搜 (原栅格) ----
    for (double yaw = previous_yaw - yaw_range;
      yaw <= previous_yaw + yaw_range + 1e-9; yaw += yaw_step)
    {
      for (double x = previous_x - translation_range;
        x <= previous_x + translation_range + 1e-9; x += translation_step)
      {
        for (double y = previous_y - translation_range;
          y <= previous_y + translation_range + 1e-9; y += translation_step)
        {
          double score = 0.0;

          if (!score_at(x, y, yaw, score)) {
            continue;
          }

          if (score > best_score) {
            best_score = score;
            best_x = x;
            best_y = y;
            best_yaw = yaw;
          }
        }
      }
    }

    // ---- 亚格细化: 在粗解邻域内用 1 格/1° 再搜一遍 ----
    //   粗步长 (0.2 m/1.0 m) 远大于栅格 (0.03~0.05 m), 粗解被量化到粗格点上;
    //   细化把修正量拉到格级精度, 消除"在粗格点之间来回跳"的观感, 且不增加
    //   全局粗搜的候选数 (性能不变)。
    if (best_score >= 0.0) {
      const double coarse_x = best_x;
      const double coarse_y = best_y;
      const double coarse_yaw = best_yaw;
      // 细化范围取 ±5 格: 必须覆盖粗搜步长(0.2 m)带来的最大半格误差(0.1 m),
      //   否则 0.03 m 网格下 ±3 格(0.09 m)可能够不到真值, 细化也就无从收敛。
      const double fine_range = 5.0 * config.resolution;
      const double fine_step = config.resolution;
      const double fine_yaw_range = 5.0 * M_PI / 180.0;
      const double fine_yaw_step = 1.0 * M_PI / 180.0;

      for (double yaw = coarse_yaw - fine_yaw_range;
        yaw <= coarse_yaw + fine_yaw_range + 1e-9; yaw += fine_yaw_step)
      {
        for (double x = coarse_x - fine_range;
          x <= coarse_x + fine_range + 1e-9; x += fine_step)
        {
          for (double y = coarse_y - fine_range;
            y <= coarse_y + fine_range + 1e-9; y += fine_step)
          {
            double score = 0.0;

            if (!score_at(x, y, yaw, score)) {
              continue;
            }

            if (score > best_score) {
              best_score = score;
              best_x = x;
              best_y = y;
              best_yaw = yaw;
            }
          }
        }
      }
    }

    if (best_score < s_.pose_correction_score_min_) {
      const int fails = s_.pose_correction_local_fail_count_.fetch_add(1) + 1;
      RCLCPP_WARN_THROTTLE(
        logger_, *clock_, 3000,
        "冻结历史图配准失败: score=%.3f < %.3f, 沿用上次校正值 "
        "(连续失败 %d 帧, 达 %d 帧触发全局兜底搜索)",
        best_score, s_.pose_correction_score_min_, fails,
        s_.pose_correction_global_trigger_fails_);
      return false;
    }

    // 单帧校正变化上限 —— 改为"速率限制"而非硬拒绝。
    //   原实现: 变化超过上限就 return false (拒绝并沿用上次值)。问题是当前修正量
    //   一旦落后于真值 (或停在评分平台区), 合法的大修正会被同一条规则永久拒绝 ->
    //   修正量冻结、点云一直偏离, 且不再发布 /pose_correction (网页/桥接失去输入)。
    //   现改为: 每帧最多朝目标移动 max_delta, 既抑制突跳, 又允许连续追赶。
    const double delta = std::hypot(best_x - previous_x, best_y - previous_y);

    if (s_.pose_correction_max_delta_m_ > 0.0 &&
      delta > s_.pose_correction_max_delta_m_)
    {
      const double scale = s_.pose_correction_max_delta_m_ / delta;
      best_x = previous_x + (best_x - previous_x) * scale;
      best_y = previous_y + (best_y - previous_y) * scale;
      best_yaw = wrapAngle(
        previous_yaw + wrapAngle(best_yaw - previous_yaw) * scale);
      RCLCPP_WARN_THROTTLE(
        logger_, *clock_, 3000,
        "校正变化=%.2f m 超过单帧上限, 按 %.2f m/帧 速率逼近",
        delta, s_.pose_correction_max_delta_m_);
    }

    // ---- 时序滤波: 滞回 + EMA (治"乱飘"的关键) ----
    //   原实现把单帧最优解直接落盘, 估计噪声 1:1 变成整帧点云的位移。
    //   滞回: 新解须比"当前解"评分高出一档才接受, 否则保持不动 (抑制抖动);
    //   EMA : 接受后按 alpha 平滑过渡, 避免一帧跳到新值;
    //   死区: 半格以内的调整不落盘, 抑制亚格噪声引起的可见抖动。
    double current_score = 0.0;
    const bool current_scored =
      score_at(previous_x, previous_y, previous_yaw, current_score);

    double target_x = best_x;
    double target_y = best_y;
    double target_yaw = best_yaw;

    if (current_scored &&
      best_score < current_score + s_.pose_correction_score_gain_)
    {
      target_x = previous_x;
      target_y = previous_y;
      target_yaw = previous_yaw;
    }

    const double alpha =
      std::min(1.0, std::max(0.05, s_.pose_correction_ema_alpha_));
    const double smooth_x = previous_x + alpha * (target_x - previous_x);
    const double smooth_y = previous_y + alpha * (target_y - previous_y);
    const double smooth_yaw =
      wrapAngle(previous_yaw + alpha * wrapAngle(target_yaw - previous_yaw));

    double apply_x = smooth_x;
    double apply_y = smooth_y;

    if (std::hypot(apply_x - previous_x, apply_y - previous_y) <
      0.5 * config.resolution)
    {
      apply_x = previous_x;
      apply_y = previous_y;
    }

    setPoseCorrection2D(apply_x, apply_y, smooth_yaw);
    s_.pose_correction_local_fail_count_.store(0);

    if (global_search) {
      s_.pose_correction_last_global_sec_.store(now_sec);
    }

    RCLCPP_INFO_THROTTLE(
      logger_, *clock_, 3000,
      "冻结历史图配准成功: score=%.3f (当前解 %.3f), "
      "map->odom correction=(%.2f, %.2f, %.1f deg)",
      best_score, current_score, apply_x, apply_y, smooth_yaw * 180.0 / M_PI);
    return true;
    // 职责: 2D 栅格配准: 粗搜(±range/步长) + 亚格细化 + 单帧速率限幅 + 滞回/EMA/死区; 失败计数达阈值触发全局重搜; 成功则 setPoseCorrection2D
  }//这整段代码就像一个不断试错的瞄准镜：抽出 300 个点当“子弹”。把子弹打在“基准图”上，看打中多少个（打分）。不断调整枪口（移动、旋转），找到打得最准的角度。加一堆保护机制（限制移动幅度、加平滑、太小的移动不理会），防止枪口乱抖。

void PoseCorrector::correctCloudForPose(std::vector<Point> & cloud)
{    if (!s_.dynamic_obstacle_enabled_.load()) {
      return;
    }

    // 修正来源二选一:
    //   apply_pose_correction=true : 本节点自带的 2D 栅格配准估计并发布;
    //   apply_pose_correction=false: 使用订阅到的外部修正量 (如 reloc_3d GICP),
    //     本节点不估计、不发布, 只把外部修正施加到点云 (动态障碍检测/绿层/
    //     Nav2 点云全部基于修正后的点云, 与底图保持一致)。
    if (s_.apply_pose_correction_) {
      estimatePoseCorrection(cloud);
    }

    const PoseCorrection correction = getPoseCorrection();
    if (!correction.valid) {
      return;
    }

    for (auto & point : cloud) {
      nav::tools::transformPointByCorrection(point, correction);
    }
    // 职责: 按 s_.apply_pose_correction_ 二选一(自估 / 外部修正)后把整帧点云变换到 map 系
  }


}  // namespace nav::tasks
