#pragma once

// 任务层共享状态: 原 RealtimePgmNode 的"数据成员"整体搬到这里。
//   节点只保留 ROS 实体(订阅/发布器/定时器)与 io 对象, 并把本结构按引用交给各 Task;
//   这样 tasks 既不依赖 src, 也不必把 100 多个成员拆成十几份互相传递。
//   后续可再按类拆分所有权 (见 docs/split/05_node.md 成员去向表), 拆分时字段名保持不变。

#include <linux/can.h>   // canid_t

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <mutex>
#include <string>
#include <vector>

#include "rclcpp/time.hpp"

#include "constants.hpp"
#include "grid_geom.hpp"
#include "odom_state.hpp"
#include "ros_path_pub.hpp"
#include "timed_cloud.hpp"
#include "track_types.hpp"
#include "types.hpp"

namespace nav::tasks
{

using Point = nav::tools::Point;
using Config = nav::tools::Config;
using PoseCorrection = nav::tools::PoseCorrection;
using LookaheadView = nav::tools::LookaheadView;
using TimedCloud = nav::io::TimedCloud;
using ChaseTrackPoint = nav::io::ChaseTrackPoint;
using HoldObstacleCluster = nav::tools::HoldObstacleCluster;
using FootprintBounds = nav::tools::FootprintBounds;

// 运动帧协议常量 (原类内 static constexpr, 现为 tools 命名空间级常量)
using nav::tools::kMotionMaxSpeed;
using nav::tools::kMotionSpeedScale;
using nav::tools::kSlowRadiusTime;

struct State
{
  // ==================== 成员变量 (与原文件同序同名) ====================
  std::string cloud_topic_;
  int render_period_ms_{200};
  std::mutex cloud_mutex_;
  std::vector<Point> latest_cloud_;
  bool received_cloud_{false};
  std::size_t cloud_frames_{0};
  // ---------------- 调试日志 / 异常快照 ----------------
  bool debug_log_enabled_{true};
  std::string debug_log_dir_{"log"};
  bool debug_pcd_enabled_{true};
  int debug_pcd_max_files_{200};
  double debug_cloud_count_jump_ratio_{3.0};
  int debug_cloud_count_jump_delta_{20000};
  double debug_centroid_jump_m_{1.5};
  std::mutex debug_log_mutex_;
  // 逐帧点云统计 CSV 由 io/DebugLogFile 持有 (见 debug_log_)
  std::size_t debug_pcd_saved_{0};       // 已保存的 PCD 快照数
  std::size_t debug_frame_index_{0};     // 调试日志帧号 (独立于 cloud_frames_)
  bool debug_prev_valid_{false};         // 上帧统计是否有效 (用于突增判定)
  // 里程计位姿跳变检测 (仅在 odom 回调线程访问, 无需加锁)
  bool debug_prev_odom_valid_{false};
  double debug_prev_odom_x_{0.0};
  double debug_prev_odom_y_{0.0};
  double debug_prev_odom_yaw_{0.0};
  double debug_odom_jump_m_{0.5};        // 单帧位移超此值判为跳变 (m)
  double debug_odom_jump_yaw_{0.52};     // 单帧偏航超此值判为跳变 (rad, ~30°)
  // 位姿跳变"拒绝窗口": 检出跳变后, 截止时刻之前到达的点云帧一律丢弃。
  //   在 odom 回调线程写、cloud 回调线程读, 故均用原子量保证跨线程可见性。
  //   截止时刻用 header.stamp 的秒数 (本机时钟, 与点云同源) 表示。
  double pose_jump_reject_sec_{0.8};     // 拒绝窗口时长 (s), <=0 关闭
  std::atomic<bool> pose_jump_has_until_{false};
  std::atomic<double> pose_jump_until_sec_{0.0};
  // 历史图占据比例暴涨检测 (仅在渲染线程访问, 无需加锁)
  bool debug_prev_occ_valid_{false};
  double debug_prev_occ_ratio_{0.0};
  double debug_occ_ratio_jump_{0.15};    // 单帧占比涨幅超此值 -> WARN
  std::size_t debug_prev_points_{0};     // 上帧点数
  double debug_prev_cx_{0.0};            // 上帧质心
  double debug_prev_cy_{0.0};
  double debug_prev_cz_{0.0};
  std::mutex config_mutex_;
  Config config_{};
  bool config_changed_{false};
  std::string image_topic_;
  std::string cloud_preview_topic_;
  int cloud_preview_max_points_{15000};
  std::deque<TimedCloud> history_;
  // 网页"刷新累计图"请求标志, 由参数回调置位, 渲染线程消费
  std::atomic<bool> history_reset_requested_{false};
  std::string history_image_topic_;
  // ---------- 历史累计图导出 / 导入 ----------
  // 导出目录 (由网页端写入 export_map_dir 参数指定), 本节点在该目录生成
  //   map.pgm / map.yaml / map_clouds.bin 三个中间文件, 网页端打包 zip 下载。
  std::string export_map_dir_;
  std::string export_map_name_;
  std::atomic<bool> export_map_requested_{false};
  // 导入目录 (网页端解包 zip 后写入), 本节点从该目录读取上述三个文件恢复。
  std::string import_map_dir_;
  std::atomic<bool> import_map_requested_{false};
  // 导入的成品历史图 (mono8: 0=占据, 205=未知): 非空时作为网页底图优先发布,
  //   并作为动态障碍基准 (static_obstacle_mask_) 的来源。
  std::mutex imported_map_mutex_;
  std::vector<uint8_t> imported_map_pixels_;
  int imported_map_width_{0};
  int imported_map_height_{0};
  bool imported_map_valid_{false};
  // ---------- 动态障碍 (可变障碍): 锁定历史累计图后, 新出现的障碍单独成层 ----------
  // 静态基准栅格: 锁定那一刻由当前历史累积图投票生成, 作为"什么是静态环境"的依据
  std::mutex dynamic_mutex_;
  std::vector<uint8_t> static_obstacle_mask_;
  // 配准评分容差掩码: static_obstacle_mask_ 再膨胀 1 格 (buildStaticBaseline 生成)。
  //   搜索步长 (0.2 m/1.0 m) 远大于栅格边长, 若按"恰好落在占据格"评分, 候选
  //   分数退化为噪声 -> 修正量乱跳。预膨胀后评分仍是单次查表。
  std::vector<uint8_t> static_obstacle_tolerance_;
  // 本帧绿色层点云 (= 自过滤整帧 − 基准占据格), 供渲染线程发布绿色栅格图
  std::vector<Point> latest_dynamic_obstacles_;
  std::atomic<bool> dynamic_obstacle_enabled_{false};
  // 锁定后发布避障点云时, 是否把"冻结的静态基准障碍"一并并入 marking:
  //   true(默认) = 现状: 历史累计图里的静态障碍每帧重贴到 Nav2, 保证不撞冻结障碍;
  //   false      = 只标记当帧动态点。用于验证/规避"基准重贴导致障碍背后阴影
  //                残留成长条红区"这一路径 (见 publishDynamicObstacleCloud)。
  bool dynamic_obstacle_mark_static_baseline_{true};
  std::string pose_correction_topic_{"/pose_correction"};
  double pose_correction_global_period_sec_{1.0};
  double pose_correction_global_range_m_{15.0};
  double pose_correction_local_range_m_{1.0};
  double pose_correction_score_min_{0.12};
  double pose_correction_max_delta_m_{0.3};
  // 时序滤波: EMA 平滑系数 (1 = 不平滑) 与滞回增益阈值
  //   (新解评分须比当前解高出该值才接受, 否则保持当前修正量不动)
  double pose_correction_ema_alpha_{0.5};
  double pose_correction_score_gain_{0.05};
  // 全局兜底搜索触发条件: 局部搜索连续失败达到该帧数才做 ±15 m/±180° 全搜
  int pose_correction_global_trigger_fails_{5};
  // 修正来源: true=本节点 2D 配准 (估计+发布); false=订阅外部 /pose_correction
  bool apply_pose_correction_{false};
  std::atomic<int> pose_correction_local_fail_count_{0};
  std::atomic<double> pose_correction_last_global_sec_{ -std::numeric_limits<double>::infinity()};
  std::mutex pose_correction_mutex_;
  double baseline_pose_x_{0.0};
  double baseline_pose_y_{0.0};
  double baseline_pose_yaw_{0.0};
  bool baseline_pose_valid_{false};
  // 位姿修正量 (map->odom, SE(3)): 由本节点自带 2D 栅格配准提供
  PoseCorrection pose_correction_;
  std::string dynamic_obstacle_topic_;
  std::string dynamic_obstacle_image_topic_;
  // 上次是否已发布过动态障碍图: 用于解锁后补发一张空图, 让网页绿色层消失
  bool dynamic_image_published_{false};
  // ---------- 自过滤点云 (供 Nav2 obstacle_layer 的清除射线) ----------
  // 车体自过滤后的完整当前帧点云 (静态+动态), 以 base_link 帧发布。
  // 作用: obstacle_layer 的 pointcloud 源此前因无人发布该话题而空转, 补上之后
  // 清除射线从车体当前位置射出, 可把旧红色残留清成空闲 (详见 publishSelfFilteredCloud)。
  std::string self_filtered_topic_;
  double self_filtered_publish_rate_{10.0};
  int self_filtered_max_points_{6000};
  // ---------- 清除射线点云 (让红色代价区域实时跟随绿色障碍消失) ----------
  // 每帧向 nav2_params.yaml 的 clear_ring 源 (marking:false / clearing:true)
  // 发一圈 base_link 系的稀疏点, 让 obstacle_layer 从车体原点向四周射线清除
  // 旧红格。见 publishClearRingCloud。
  std::string clear_ring_topic_;
  int clear_ring_points_{72};
  double clear_ring_radius_{1.2};
  // ---------- 刷新历史图时整张清空 Nav2 红色代价区 ----------
  // 见 clearCostmaps: 异步调 ClearEntireCostmap 清空局部/全局代价地图。
  bool clear_costmap_on_history_reset_{true};
  std::string clear_local_costmap_service_;
  std::string clear_global_costmap_service_;

  // ---- 代价图周期性自动清理 (obstacle_layer 阴影残留的兜底) ----
  //   obstacle_layer 是累积栅格, 格子只能被"清除射线"擦掉; 而 Nav2 的 raytrace
  //   是"原点 -> 每个点"的直线, 射线打到障碍就停, 障碍背后的径向阴影里没有
  //   任何射线经过 -> 曾经标记过的格子永久残留 (网页上的长条红区), 且刷新时
  //   clear_entirely 清完会被层内标记/当前观测重新贴回来。
  //   兜底策略: 车静止且未导航时, 每 costmap_auto_clear_period_ 秒整体清一次,
  //   让残留最多存活一个周期; 行驶中不触发, 避免打断 local costmap 避障连续性。
  bool costmap_auto_clear_enabled_{true};
  double costmap_auto_clear_period_{3.0};   // 静止持续多久后清一次 (s)
  double costmap_auto_clear_move_eps_{0.03};  // 判定"静止"的位移阈值 (m)
  // 行驶中也按 costmap_auto_clear_period_ 周期整清 (默认关, 保持原有"仅静止才清"):
  //   true 时不再看"是否静止/是否导航", 每 period 秒清一次局部+全局代价图。
  //   整清后下一帧只会重贴"当前观测点 + 基准格", 被遮挡的阴影格没有观测、
  //   基准里也没有它们 -> 变回空闲(cost 0/透明), 不再残留成长条红区。
  //   注意: 清空瞬间代价图会短暂没有致命格 (底盘运动帧由本节点自行计算,
  //   不依赖 Nav2 controller 的 cmd_vel), 主要影响 Nav2 规划与网页显示。
  bool costmap_auto_clear_while_moving_{false};
  // 服务客户端由 io/Nav2ServiceClient 持有 (见 nav2_client_)
  // ---------- 导航运动控制 (Nav2 全局路径 -> 8 字节运动帧) ----------
  // 运动帧话题: uint8[8], 对应接收方 0xFF 报文 Data[0..7]:
  //   [0] bit0=control bit1=shoot, [1-2] tar_yaw(H/L), [3-4] tar_pitch(H/L),
  //   [5-7] vx/vy 各 12 位有符号量 (单位 1/scale m/s)
  std::string motion_topic_;
  // 运动状态回显话题 (std_msgs/String JSON): 网页显示"为什么没动/正在跟什么"
  std::string motion_status_topic_{"/nav_motion_status"};
  int motion_control_{1};          // control 位取值 (0=停止 / 1=运动)
  double motion_vx_scale_{kMotionSpeedScale};  // vx 量化系数: raw = vx(m/s) * scale
  double motion_vy_scale_{kMotionSpeedScale};  // vy 量化系数: raw = vy(m/s) * scale
  double motion_rate_hz_{100.0};   // 运动帧下发频率 (100 Hz => 10 ms 一帧)
  std::string odom_topic_;
  std::string global_plan_topic_;
  std::string local_plan_topic_;
  // 路径跟随参数 (速度以车体系为参考: vx=车头前方, vy=车辆左手边)
  double motion_target_speed_{1.00};
  double motion_lookahead_{0.45};
  double motion_lookahead_speed_gain_{0.52};
  double motion_lookahead_max_{1.50};
  double motion_yaw_kp_{1.20};
  double motion_goal_tolerance_{0.25};
  // 到达后位置校验阈值 (m): 车体中心 -> 用户目标点; 超过则用自建 A* 重新导航
  double motion_goal_check_tolerance_{0.35};
  // 位置校验失败时用自建 A* 重新导航的最大重试次数
  int motion_goal_check_max_retry_{2};
  // 位置校验失败重试计数 (每次新导航/新目标点清零, 达到上限则彻底停车)
  int motion_goal_check_retry_{0};
  // "校验失败已改用 A* 重导航"标志: true 时暂时无视 Nav2 路径, 由 A* 接管直到
  //   车体驶离到达半径 (再交还 Nav2), 避免旧 Nav2 末点让每帧都重触发校验
  bool motion_goal_check_replan_{false};
  double motion_max_lateral_{0.0};
  double motion_slow_radius_{0.0};
  double motion_min_speed_{0.08};
  // "车体中心 -> 雷达原点" 的平移, 表达在车体系, 数值为 lidar_to_base
  // (雷达系表达) 的反向量。使用时必须做减法反推车体中心:
  //   base = lidar_odom - R(yaw) * motion_base_to_lidar   (勿写成加法!)
  // 详见 computeFollowCommand 步骤 0 处的说明。
  double motion_base_to_lidar_x_{-0.239};
  double motion_base_to_lidar_y_{0.158};
  // ---- 自建 A* 兜底规划器 (详见 planAstarPath) ----
  bool astar_enabled_{true};           // 是否启用 A* 兜底 (/plan 不可用时)
  double astar_speed_{-1.0};           // 兜底跟随速度 (m/s), <=0 跟随 motion_target_speed
  double astar_inflate_radius_{0.50};  // 硬性最小间距 (m): 车体中心 -> 障碍
  double astar_cost_reach_{0.60};      // 软性避让范围 (m): 障碍邻近代价影响半径
  double astar_obstacle_penalty_{0.8}; // 靠障碍代价惩罚权重 (越大越远离障碍)
  double astar_path_spacing_{0.15};    // A* 路径抽稀间距 (m), <=0 不抽稀
  // A* 重算限频 (详见参数声明处): 时间上限 + 位移触发, 防止 100 Hz 重算阻塞运动线程
  double astar_replan_interval_{0.20};
  double astar_replan_move_dist_{0.05};
  std::string goal_pose_topic_;        // Web 目标点话题 (PoseStamped, map 系)
  std::string astar_plan_topic_;       // A* 路径发布话题 (Path, map 系)
  // ---------- 占点 (hold point) 行为 ----------
  // 行为: 车辆前往"占点中心"驻守, 实时计算"威胁障碍 -> 占点中心"的行进路线,
  //   抢先机动到该路线上用车体阻挡。无威胁时回到占点中心。
  // 安全: 硬性间距复用 astar_inflate_radius_ (0.50 m, 与 Nav2 robot_radius 同口径),
  //   任何时刻车体中心到障碍都不得小于该值 —— 若机动会导致越界则拒绝该机动。
  mutable std::mutex hold_point_mutex_;
  bool hold_point_enabled_{false};     // 占点模式开关 (网页按钮)
  double hold_point_x_{0.0};           // 占点中心 (map 系, m)
  double hold_point_y_{0.0};
  double hold_point_radius_{1.50};     // 占点范围 (m): 半径内的障碍才算威胁
  double hold_point_speed_{-1.0};      // 占点机动速度 (m/s), <=0 跟随 motion_target_speed
  double hold_point_slow_radius_{-1.0};  // 占点减速起始距离 (m), <0 自动取常规的一半
  double hold_point_standoff_scale_{1.10};  // 拦截点距障碍 = k * 硬性间距
  double hold_point_recenter_deadband_{0.08};    // 回位死区 (m)
  std::string hold_point_status_topic_;
  std::string hold_point_viz_topic_;
  // 当前仲裁出的威胁 (供网页展示): 位置/到中心直线距离/是否已就位阻挡
  bool hold_point_threat_valid_{false};
  double hold_point_threat_x_{0.0};
  double hold_point_threat_y_{0.0};
  double hold_point_threat_dist_{0.0};   // 威胁障碍到占点中心的直线距离 (m)
  double hold_point_block_x_{0.0};       // 计算出的阻挡站位点
  double hold_point_block_y_{0.0};
  // ---------- 追击 (chase) 模式 ----------
  // 行为: 网页锁定历史图后点"选择追击目标"并点图 -> 锁定最近障碍簇为目标;
  //   每帧重新定位目标并维持约 chase_radius_ 的环形跟随 (太近退/太远进);
  //   车体与目标连线被障碍挡住时用 A* 绕行; 目标丢失时直接停车等待重新出现。
  //   控制复用 computeFollowCommand。
  mutable std::mutex chase_mutex_;
  bool chase_enabled_{false};        // 追击模式开关 (网页按钮)
  double chase_pick_x_{0.0};         // 目标点选点 (map 系, m), 用于首次锁定目标簇
  double chase_pick_y_{0.0};
  double chase_radius_{1.0};         // 环形跟随半径 (m)
  double chase_deadband_{0.15};      // 环形死区 (m)
  double chase_speed_{-1.0};         // 追击速度 (m/s), <=0 跟随 motion_target_speed_
  double chase_lock_radius_{1.0};    // 首次锁定命中半径 (m)
  double chase_track_radius_{5.0};   // 每帧重定位搜索半径 (m)
  double chase_track_history_sec_{30.0};     // 目标轨迹记录时长 (s)
  double chase_track_record_interval_{0.2};  // 目标轨迹记录间隔 (s)
  std::string chase_status_topic_;
  std::string chase_viz_topic_;
  std::string chase_track_topic_;
  // 目标锁定/跟踪状态 (供追击主逻辑与网页展示)
  bool chase_target_valid_{false};      // 是否已锁定目标
  double chase_target_x_{0.0};          // 当前目标位置 (map 系, m)
  double chase_target_y_{0.0};
  double chase_goal_x_{0.0};            // 本帧期望到达点 (站位点)
  double chase_goal_y_{0.0};
  // 目标历史轨迹 (map 系): 记录目标位置与时间, 供丢失后回溯与网页绘制
  // 轨迹条目类型见 io/track_types.hpp (含 rclcpp::Time, 故放 io 层)
  std::deque<ChaseTrackPoint> chase_track_;
  rclcpp::Time chase_last_record_time_{0, 0, RCL_ROS_TIME};
  // A* 路径缓存 (供限频复用): 上次规划结果 + 规划时刻 + 规划时车体中心
  std::vector<Point> astar_cached_path_;
  rclcpp::Time astar_last_plan_time_{0, 0, RCL_ROS_TIME};
  double astar_last_plan_x_{0.0};
  double astar_last_plan_y_{0.0};
  bool astar_cache_valid_{false};
  // Web 目标点缓存 (由 goalPoseCallback 写入, 供 A* 作为终点)
  float goal_x_{0.0F};
  float goal_y_{0.0F};
  bool goal_received_{false};
  rclcpp::Time goal_recv_time_{0, 0, RCL_ROS_TIME};
  std::mutex motion_mutex_;
  bool motion_active_{false};        // 是否正在按路径运动
  // "等待路径"态: /plan 过期/缺失时不再真正停车, 而是保持运动态、下发 0 速等待
  // Nav2 重规划; 新路径一到立即恢复跟随。自建 A* 兜底也只在等待态下进行。
  bool motion_waiting_{false};       // 是否处于"无有效路径, 等待重规划"状态
  double odom_x_{0.0};               // 最新雷达位姿 (map 系)
  double odom_y_{0.0};
  double odom_yaw_{0.0};
  bool odom_received_{false};
  rclcpp::Time odom_stamp_{0, 0, RCL_ROS_TIME};
  std::vector<Point> motion_plan_;   // Nav2 全局路径 (map 系)
  bool motion_plan_received_{false};
  rclcpp::Time motion_plan_stamp_{0, 0, RCL_ROS_TIME};
  // 全局路径新鲜度监督: /plan 超过 motion_plan_timeout_ 秒未更新 -> 判定
  // Nav2 已停止重规划(导航完成/中止/取消), 立即停车, 不再按过期路径盲跑。
  // recv_time 用本机时钟记录 (见 planCallback)。
  double motion_plan_timeout_{1.0};
  rclcpp::Time motion_plan_recv_time_{0, 0, RCL_ROS_TIME};
  std::vector<Point> local_plan_;    // Nav2 局部路径 (map 系, 含避障)
  bool local_plan_received_{false};
  rclcpp::Time local_plan_stamp_{0, 0, RCL_ROS_TIME};
  double local_plan_timeout_{0.5};   // 局部路径超时 (s), 超时回退全局路径
  // 网页"开始运动"/"停止运动"请求标志, 由参数回调置位, 运动线程消费
  std::atomic<bool> motion_start_requested_{false};
  std::atomic<bool> motion_stop_requested_{false};
  // 运动状态回显: "为什么没动" (未收到里程计 / 无 /plan 也无目标点 / 已在阈值内 /
  //   A* 兜底失败 / 正常跟随中 ...)。由 MotionController 与运动线程写入,
  //   运动线程按 5 Hz 节流发到 motion_status_topic 供网页显示 —— 避免只有终端
  //   WARN 里才看得到拒绝原因。
  std::mutex motion_status_mutex_;
  std::string motion_status_{"未开始: 等待网页点“开始运动”"};

  void setMotionStatus(const std::string & text)
  {
    std::lock_guard<std::mutex> lock(motion_status_mutex_);
    motion_status_ = text;
  }

  std::string motionStatusSnapshot()
  {
    std::lock_guard<std::mutex> lock(motion_status_mutex_);
    return motion_status_;
  }

  // 路径跟随可视化快照 (前视点/车体中心/速度矢量/车头航向), 供网页读取
  std::mutex lookahead_mutex_;
  LookaheadView lookahead_view_{};
  // ---------- SocketCAN 直发 (把运动帧原样写进 CAN 总线) ----------
  // 开启后无需任何桥接节点: 运动线程产出的 8 字节帧同时发布话题并 write() 到 can0
  std::atomic<bool> can_enabled_{false};
  std::string can_interface_{"can0"};
  canid_t can_id_{0xFF};
  int can_send_period_ms_{10};       // 直发限频周期 (10 ms => 100 Hz 上限)

  // ==================== 跨层快照 (持锁拷贝给 io / tools 用) ====================
  // 拆分要点: io 层不接收 tasks 结构, 只接收"数值资产"; 这些函数就是取快照的唯一入口。

  nav::io::OdomState odomSnapshot()
  {
    nav::io::OdomState odom;

    std::lock_guard<std::mutex> lock(motion_mutex_);
    odom.valid = odom_received_;
    odom.x = odom_x_;
    odom.y = odom_y_;
    odom.yaw = odom_yaw_;
    odom.stamp = odom_stamp_;
    odom.base_to_lidar_x = motion_base_to_lidar_x_;
    odom.base_to_lidar_y = motion_base_to_lidar_y_;
    return odom;
  }

  nav::tools::Config configSnapshot()
  {
    std::lock_guard<std::mutex> lock(config_mutex_);
    return config_;
  }

  std::vector<std::uint8_t> baselineSnapshot()
  {
    std::lock_guard<std::mutex> lock(dynamic_mutex_);
    return static_obstacle_mask_;
  }

  // 车体自过滤 AABB (tools::clearVehicleFootprint / filterVehicleFootprintPoints 需要)
  nav::tools::FootprintBounds footprint(const nav::tools::Config & config)
  {
    const nav::io::OdomState odom = odomSnapshot();
    return nav::tools::computeVehicleFootprint(
      config, odom.valid, odom.x, odom.y, odom.yaw,
      odom.base_to_lidar_x, odom.base_to_lidar_y);
  }

  nav::io::HoldPointStatus holdPointSnapshot()
  {
    nav::io::HoldPointStatus status;

    std::lock_guard<std::mutex> lock(hold_point_mutex_);
    status.enabled = hold_point_enabled_;
    status.x = hold_point_x_;
    status.y = hold_point_y_;
    status.radius = hold_point_radius_;
    status.threat_valid = hold_point_threat_valid_;
    status.threat_x = hold_point_threat_x_;
    status.threat_y = hold_point_threat_y_;
    status.threat_dist = hold_point_threat_dist_;
    return status;
  }

  nav::io::ChaseStatus chaseStatusSnapshot()
  {
    nav::io::ChaseStatus status;

    std::lock_guard<std::mutex> lock(chase_mutex_);
    status.enabled = chase_enabled_;
    status.valid = chase_target_valid_;
    status.target_x = chase_target_x_;
    status.target_y = chase_target_y_;
    status.goal_x = chase_goal_x_;
    status.goal_y = chase_goal_y_;
    status.radius = chase_radius_;
    status.track_radius = chase_track_radius_;
    status.track_size = chase_track_.size();
    return status;
  }

  std::vector<nav::io::ChaseTrackPoint> chaseTrackSnapshot()
  {
    std::lock_guard<std::mutex> lock(chase_mutex_);
    return std::vector<nav::io::ChaseTrackPoint>(
      chase_track_.begin(), chase_track_.end());
  }
};

}  // namespace nav::tasks
