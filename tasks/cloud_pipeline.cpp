#include "cloud_pipeline.hpp"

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

CloudPipeline::CloudPipeline(State & s_, rclcpp::Logger logger_, rclcpp::Clock::SharedPtr clock_, DynamicSplitter & split_, PoseCorrector & pose_, DebugLogger & logger_task_, nav::io::RosCloudPublisher & cloud_pub_)
: s_(s_),
  logger_(std::move(logger_)),
  clock_(std::move(clock_)),
  split_(split_),
  pose_(pose_),
  logger_task_(logger_task_),
  cloud_pub_(cloud_pub_)
{
}


void CloudPipeline::cloudCallback( const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{    if (!nav::io::hasField(*msg, "x") ||
      !nav::io::hasField(*msg, "y") ||
      !nav::io::hasField(*msg, "z"))
    {
      RCLCPP_WARN_THROTTLE(
        logger_,
        *clock_,
        2000,
        "点云缺少 x/y/z 字段，跳过当前帧");
      return;
    }

    const std::size_t raw_point_count =
      static_cast<std::size_t>(msg->width) *
      static_cast<std::size_t>(msg->height);
    const rclcpp::Time cloud_stamp = msg->header.stamp;

    std::vector<Point> new_cloud;
    new_cloud.reserve(raw_point_count);

    try {
      sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
      sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");
      sensor_msgs::PointCloud2ConstIterator<float> iter_z(*msg, "z");

      for (; iter_x != iter_x.end();
        ++iter_x, ++iter_y, ++iter_z)
      {
        const float x = *iter_x;
        const float y = *iter_y;
        const float z = *iter_z;

        if (std::isfinite(x) &&
          std::isfinite(y) &&
          std::isfinite(z))
        {
          new_cloud.push_back({x, y, z});
        }
      }
    } catch (const std::exception & e) {
      RCLCPP_WARN(
        logger_,
        "解析 PointCloud2 失败: %s",
        e.what());
      return;
    }

    // 解析后有效点数 (isfinite 过滤后); raw 与 valid 之差即 NaN/Inf 点数
    const std::size_t valid_point_count = new_cloud.size();

    // ---- 位姿跳变"拒绝窗口": 丢弃该帧, 阻止错位点云污染地图 ----
    // 原理: 里程计跳变后, 本帧已是 map 系的点云会被整体搬到错误位置。若照常写入
    //   历史缓冲, 只要错位持续 >= history_min_hits 帧就被判成占据, 并留存整个
    //   history_duration (默认 300 s); 同时经 publishSelfFilteredCloud/
    //   publishDynamicObstacleCloud 以 marking 进 Nav2, inflate 后形成大片假红区,
    //   直接导致导航中止。
    //   处理: 窗口内(默认跳变后 0.8 s)的点云帧一律丢弃 —— 不入历史缓冲、不发
    //   Nav2、不做动态障碍判定; 仅保留上面的预览发布与下方 s_.latest_cloud_ 更新,
    //   使网页仍能看到实时点云。历史缓冲按既定策略"只丢帧、不清空", 靠后续正常
    //   帧与滑动时间窗自然淘汰旧数据。
    if (s_.pose_jump_reject_sec_ > 0.0 && s_.pose_jump_has_until_.load()) {
      const double cloud_sec = cloud_stamp.seconds();

      if (cloud_sec <= s_.pose_jump_until_sec_.load()) {
        {
          std::lock_guard<std::mutex> lock(s_.cloud_mutex_);
          s_.latest_cloud_.swap(new_cloud);
          s_.received_cloud_ = true;
          ++s_.cloud_frames_;
        }
        RCLCPP_WARN_THROTTLE(
          logger_,
          *clock_,
          2000,
          "位姿跳变拒绝窗口内, 已丢弃当前点云帧 (不写入历史/不发 Nav2)");
        return;
      }
      // 窗口已过, 关闭标记, 恢复正常处理
      s_.pose_jump_has_until_ = false;
    }

    // 锁定历史图后，对当前 map 系点云进行二维校正：校正结果会同时用于
    // 动态障碍判定、Nav2 点云发布以及内部导航位姿。
    pose_.correctCloudForPose(new_cloud);

    // ---- 地图矩形范围裁剪 (开阔场景远距离回波滤波) ----
    //   开阔场景下雷达会把 xmin..xmax/ymin..ymax 之外的远距离回波一并送回。
    //   这些点既进不了栅格图, 又会被动态障碍分离判为"范围外"并持续刷 WARN。
    //   这里在校正之后、任何下游消费之前统一裁剪一次, 使:
    //     - 单帧图/历史图 (accumulateCloud)、绿色动态层 (subtractBaseline/
    //       splitDynamicObstacles)、发往 Nav2 的自过滤点云看到的都是同一份
    //       "框内点云";
    //     - splitDynamicObstacles 的 out_of_bounds 恒为 0, "范围外" WARN 消除。
    const std::size_t clipped = clipCloudToMapBounds(new_cloud, s_.configSnapshot());

    if (clipped > 0) {
      RCLCPP_DEBUG(
        logger_,
        "地图范围裁剪: 丢弃 %zu 个 xmin..xmax/ymin..ymax 之外的点 (剩余 %zu 点)",
        clipped,
        new_cloud.size());
    }

    // ---- 车体自身点云点级自过滤 (治本, 在进入任何缓冲之前执行) ----
    // 雷达装在车上, 近距离必然扫到车体/支架/线缆。若这些点随点云一起进入
    // 历史缓冲, 由于点云已是 map 系, 它们会被"烧"在当时的车体位置上; 车辆一
    // 移动, 各时刻的车体位置连起来就在历史图上留下一条"轨迹带"(假障碍)。
    // 栅格级清除 (clearVehicleFootprint) 只能挡住当前时刻的那一格方框, 挡不住
    // 历史位置, 故必须在点云入缓冲前直接剔除。
    //   放在这里(而非前面)是为了不影响 publishCloudPreview: 预览仍显示原始点云。
    //   放在 splitDynamicObstacles 之前, 是为了让车体自身点既不会进单帧图/历史
    //   缓冲, 也不会因"基准图该处为空"而被误判成动态障碍(绿色)。
    const std::size_t self_filtered =
      filterVehicleFootprintPoints(new_cloud, s_.footprint(s_.configSnapshot()));

    if (self_filtered > 0) {
      RCLCPP_DEBUG(
        logger_,
        "车体点级自过滤: 丢弃 %zu 个车体方框内的自身点 (剩余 %zu 点)",
        self_filtered,
        new_cloud.size());
    }

    // ---- 发布自过滤点云 (供 Nav2 obstacle_layer 的 clearing 射线) ----
    // 此刻 new_cloud 已是"剔除车体自身点"的完整当前帧点云 (静态墙面 + 动态障碍都
    // 在里面)。Nav2 会从 base_link 原点向每个点连线, 射线穿过的格子置为空闲 ->
    // 车体视线可达范围内的旧红色残留全部被清掉。
    //   注意: 必须在 splitDynamicObstacles 之前拷贝, 否则只剩静态点, 对人离开后
    //   的区域 (那里现在什么点都没有) 反而没有任何射线去清除。
    cloud_pub_.publishSelfFilteredCloud(new_cloud, s_.odomSnapshot());

    // ---- 动态障碍处理 (网页"锁定历史累计图"后生效) ----
    // 锁定后, 落在"静态基准图未占据格"上的点被判为临时障碍, 分两条用途:
    //   - splitDynamicObstacles: 就地剔除这些点, 使单帧图/静态图只保留环境结构;
    //   - subtractBaseline: 另出一份"整帧 − 基准占据"的绿色层点云 (不修改整帧),
    //     供绿色栅格图/避障点云使用 —— 绿色层与建图共用同一帧点云。
    // 未锁定时两者都不产出, 行为与改动前完全一致。
    std::vector<Point> dynamic_obstacles;

    // 绿色层数据源: "整帧点云 − 基准占据" (构造见 subtractBaseline)。
    //   与建图共用同一帧自过滤点云, 只把已确认为静态环境的基准格扣除, 剩余点
    //   即为绿色层显示的动态障碍。必须在 splitDynamicObstacles 之前捕获整帧:
    //   该函数是原地修改 new_cloud (把动态点摘走, 只留静态点)。
    //   非锁定模式下保持为空 (绿色层本就不发布)。
    std::vector<Point> green_layer_points;

    if (s_.dynamic_obstacle_enabled_.load()) {
      // 用整帧点云做基准扣除 (输入不修改 new_cloud, 故与下方 split 互不影响)
      split_.subtractBaseline(new_cloud, green_layer_points);

      split_.splitDynamicObstacles(new_cloud, dynamic_obstacles);

      // 即时发布: 绿色障碍出现/消失后立刻通知 Nav2, 不再等渲染定时器。
      // 放在这里(而非 renderDynamicObstaclePgm)是为了让代价地图的红色区域
      // 尽可能紧跟绿色障碍 —— 这是"实时跟随"的核心提速点。
      // 输入用 green_layer_points: 与绿色栅格层完全同源 (整帧 − 基准), 两者
      // 障碍一致; 函数内部再并入锁定的静态基准障碍, 保证不撞累计历史图里的
      // 冻结障碍。
      cloud_pub_.publishDynamicObstacleCloud(green_layer_points, s_.configSnapshot(), s_.baselineSnapshot(), s_.odomSnapshot());

      // 清除射线: 每帧都发一圈 base_link 系稀疏点到"只 clearing 不 marking"的
      // clear_ring 源上, 让 obstacle_layer 从车体原点向四周射射线, 把绿色障碍
      // 消失后残留的旧红格持续清成空闲。
      // 原理: obstacle_layer 是累积栅格, 红色只在被射线穿过时才消失; 而
      // dynamic_obstacles 源只有在障碍还看得见时才有射线, 障碍一离开就再没有
      // 点经过旧红格 -> 单靠它清不动 (原来正是"红区消失慢/残留"的根因)。
      // 为什么每帧都发而不是只在绿色消失时发: 环点落在 marking:false 的源上,
      // 本身不会被标成障碍, 恒定发射让清除覆盖不依赖"绿色是否为空"的瞬时状态,
      // 时序上更稳。详见 publishClearRingCloud。
      cloud_pub_.publishClearRingCloud(s_.odomSnapshot());
    }

    // 历史缓冲帧降采样, 控制内存占用
    std::vector<Point> history_points;

    // 动态障碍模式下本帧点云根本不进历史缓冲 (见下方 push_back 的条件), 若这里
    // 照旧降采样整帧, 就是每帧白做一次 stride 扫描 + 一次拷贝, 结果直接丢弃。
    if (!s_.dynamic_obstacle_enabled_.load()) {
      int history_max_points_per_frame = 5000;
      {
        std::lock_guard<std::mutex> lock(s_.config_mutex_);
        history_max_points_per_frame = s_.config_.history_max_points_per_frame;
      }

      const std::size_t history_cap =
        static_cast<std::size_t>(
          std::max(1, history_max_points_per_frame));

      if (new_cloud.size() > history_cap) {
        const std::size_t stride =
          (new_cloud.size() + history_cap - 1) / history_cap;

        for (std::size_t i = 0; i < new_cloud.size(); i += stride) {
          history_points.push_back(new_cloud[i]);
        }
      } else {
        history_points = new_cloud;
      }
    }

    // ---- 调试日志: 逐帧统计 + 异常检测 (点数/质心/包围盒/自过滤数) ----
    //   必须在 s_.latest_cloud_.swap(new_cloud) 之前调用 — swap 后 new_cloud 会变成
    //   旧的 s_.latest_cloud_ 内容, 统计与快照都会错。queued 用 history_points.size()
    //   (动态模式下为 0, 表示本帧不入历史缓冲)。
    logger_task_.logCloudFrame(
      cloud_stamp,
      raw_point_count,
      valid_point_count,
      self_filtered,
      history_points.size(),
      new_cloud);

    const rclcpp::Time now = clock_->now();

    {
      std::lock_guard<std::mutex> lock(s_.cloud_mutex_);
      s_.latest_cloud_.swap(new_cloud);
      // 动态障碍模式下不再累积历史: 历史图已冻结为静态基准, 继续累积会
      // 把新点云重新烧进静态图, 使动态障碍判定失去参照 (也会重现假障碍)。
      if (!s_.dynamic_obstacle_enabled_.load()) {
        s_.history_.push_back(
          TimedCloud{
            now,
            std::make_shared<std::vector<Point>>(
              std::move(history_points))});
        pruneHistory(now);
      }
      s_.latest_dynamic_obstacles_ = std::move(green_layer_points);
      s_.received_cloud_ = true;
      ++s_.cloud_frames_;
    }
    // 职责: 点云主流水线: 字段校验 -> 解析+isfinite -> 跳变拒绝窗丢弃 -> 位姿修正 -> 地图裁剪 -> 车体点级自过滤 -> 发自过滤点云 -> 动态障碍分离/绿层/清除环 -> 历史降采样 -> 调试日志 -> 入队
  }

void CloudPipeline::pruneHistory(const rclcpp::Time & now)
{    // 动态障碍模式 (网页"锁定历史累计图") 下历史缓冲已冻结: 锁定后本帧点云
    //   不再入队 (见 cloudCallback), 若仍按时长淘汰队首, 历史图会在
    //   history_duration 后被单向清空 -> 表现为"锁定后地图过一会儿自动消失"。
    //   因此锁定时直接跳过裁剪, 让历史点云保持锁定那一刻的内容。
    if (s_.dynamic_obstacle_enabled_.load()) {
      return;
    }

    double history_duration = 300.0;
    {
      std::lock_guard<std::mutex> lock(s_.config_mutex_);
      history_duration = s_.config_.history_duration;
    }

    while (!s_.history_.empty() &&
      (now - s_.history_.front().stamp).seconds() > history_duration)
    {
      s_.history_.pop_front();
    }
    // 职责: 按 history_duration 淘汰历史队列队首; 动态障碍模式下直接跳过
  }


}  // namespace nav::tasks
