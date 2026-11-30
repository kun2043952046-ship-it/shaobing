#include "realtime_pgm_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

namespace nav
{

RealtimePgmNode::RealtimePgmNode(const rclcpp::NodeOptions & options)
  : Node("real_navigation", options)
{
    Config initial_config;

    initial_config.resolution =
      declare_parameter<double>("resolution", 0.03);
    initial_config.zmin =
      declare_parameter<double>("zmin", -2.25);
    initial_config.zmax =
      declare_parameter<double>("zmax", 0.30);
    initial_config.dilate =
      declare_parameter<int>("dilate", 1);
    initial_config.baseline_dilate =
      declare_parameter<int>("baseline_dilate", -1);
    // 车体自身自过滤正方形边长 (m): 边长 1.0 m 的正方形内已占据格视为车体
    initial_config.self_filter_size =
      declare_parameter<double>("self_filter_size", 1.0);

    initial_config.xmin =
      declare_parameter<double>("xmin", -20.0);
    initial_config.ymin =
      declare_parameter<double>("ymin", -20.0);
    initial_config.xmax =
      declare_parameter<double>("xmax", 20.0);
    initial_config.ymax =
      declare_parameter<double>("ymax", 20.0);

    initial_config.output =
      declare_parameter<std::string>(
        "output", "/tmp/realtime_map.pgm");

    initial_config.history_output =
      declare_parameter<std::string>(
        "history_output", "/tmp/realtime_map_history.pgm");
    initial_config.history_duration =
      declare_parameter<double>("history_duration", 300.0);
    initial_config.history_max_points_per_frame =
      declare_parameter<int>("history_max_points_per_frame", 5000);
    initial_config.history_min_hits =
      declare_parameter<int>("history_min_hits", 2);

    {
      std::lock_guard<std::mutex> lock(state_.config_mutex_);
      state_.config_ = initial_config;
    }

    state_.cloud_topic_ =
      declare_parameter<std::string>(
        "cloud_topic", "/cloud_registered");

    // ---- 调试日志 / 异常快照 ----
    // 逐帧把点云统计 (点数/质心/包围盒/自过滤数) 写入 CSV, 供"雷达突然全是
    //   障碍"等异常事后溯源; 异常帧 (点数突增/质心跳变) 额外存一份 PCD 快照。
    state_.debug_log_enabled_ = declare_parameter<bool>("debug_log_enabled", true);
    state_.debug_log_dir_ = declare_parameter<std::string>(
      "debug_log_dir",
      "log");
    // 异常帧是否自动落盘 PCD 快照 (供离线复现)
    state_.debug_pcd_enabled_ = declare_parameter<bool>("debug_pcd_enabled", true);
    // PCD 快照落盘上限: 超过后不再保存, 避免磁盘写满
    state_.debug_pcd_max_files_ =
      declare_parameter<int>("debug_pcd_max_files", 200);
    // 点数突增判定: 本帧点数 > 上帧点数 * 该倍数 且 差值 > 阈值 -> 判为异常
    state_.debug_cloud_count_jump_ratio_ =
      declare_parameter<double>("debug_cloud_count_jump_ratio", 3.0);
    state_.debug_cloud_count_jump_delta_ =
      declare_parameter<int>("debug_cloud_count_jump_delta", 20000);
    // 质心跳变判定: 本帧质心与上帧质心距离 > 该值 (m) -> 判为异常
    state_.debug_centroid_jump_m_ =
      declare_parameter<double>("debug_centroid_jump_m", 1.5);
    // 里程计位姿跳变判定: 单帧位移/偏航超阈值 -> WARN (疑似 LIO 发散/重定位)
    state_.debug_odom_jump_m_ =
      declare_parameter<double>("debug_odom_jump_m", 0.5);
    state_.debug_odom_jump_yaw_ =
      declare_parameter<double>("debug_odom_jump_yaw_deg", 30.0) * M_PI / 180.0;
    // 位姿跳变"拒绝窗口"时长 (s): 检出跳变后, 该时长内的所有点云帧一律丢弃
    //   (不入历史缓冲/不发 Nav2), 覆盖跳变后的位姿整定过程。<=0 关闭该保护。
    state_.pose_jump_reject_sec_ =
      declare_parameter<double>("pose_jump_reject_sec", 0.8);
    // 历史图占据比例单帧涨幅超此值 -> WARN
    state_.debug_occ_ratio_jump_ =
      declare_parameter<double>("debug_occ_ratio_jump", 0.15);

    state_.render_period_ms_ =
      declare_parameter<int>("render_period_ms", 150);

    // 一次性触发参数: 网页"刷新累计图"按钮写入 true 时清空历史缓冲并重建
    declare_parameter<bool>("clear_history", false);

    // 一次性触发参数: 网页"取消导航选点"/"取消导航"按钮写入 true 时,
    //   清掉本节点记住的目标点与全局/局部路径并请求停车
    //   (只取消 Nav2 目标不够, A* 兜底会继续朝旧目标行驶)
    declare_parameter<bool>("cancel_web_goal", false);

    // ---- 历史累计图导出 / 导入 ----
    // 导出: 网页"导出地图"按钮写入 export_map_dir (服务器生成的临时目录) 并置位
    //   export_map_request=true, 本节点把历史图写成 map.pgm + map.yaml,
    //   把原始历史点云队列写成 map_clouds.bin, 由网页端打包成 zip 下载。
    // 导入: 网页上传 zip 解包后写入 import_map_dir 并置位 import_map_request=true,
    //   本节点读取 map_clouds.bin 重建历史点云队列, 读取 map.pgm/map.yaml 作为
    //   导入底图 (用于显示与静态基准)。
    state_.export_map_dir_ =
      declare_parameter<std::string>("export_map_dir", "/tmp/pgm_export");
    declare_parameter<bool>("export_map_request", false);
    state_.import_map_dir_ =
      declare_parameter<std::string>("import_map_dir", "/tmp/pgm_import");
    declare_parameter<bool>("import_map_request", false);
    // 导出 zip 文件名 (网页下载时使用), 缺失时默认 map_export.zip
    state_.export_map_name_ =
      declare_parameter<std::string>("export_map_name", "map_export.zip");

    state_.cloud_preview_topic_ =
      declare_parameter<std::string>(
        "cloud_preview_topic", "/realtime_pgm/cloud");

    state_.cloud_preview_max_points_ =
      declare_parameter<int>("cloud_preview_max_points", 15000);

    state_.history_image_topic_ =
      declare_parameter<std::string>(
        "history_image_topic", "/realtime_pgm/image_history");

    // ---- 动态障碍 (可变障碍) 模式 ----
    // 网页"锁定历史累计图"打开后:
    //   1) 历史累计图停止吸收新点云 (冻结为"静态环境"基准);
    //   2) 之后新出现的点云若落在"锁定时刻历史图未占据"的格子上, 视为
    //      临时出现的障碍 (人/车/纸箱等), 单独渲染成绿色并发布, 不写入历史图;
    //   3) 动态障碍图/点云同时供 Nav2 obstacle_layer 使用 -> 既能避障,
    //      又不会把临时障碍永久烧进静态地图 (避免"假障碍红线"永久化)。
    state_.dynamic_obstacle_enabled_ =
      declare_parameter<bool>("dynamic_obstacle_enabled", false);
    // 动态障碍点云 (世界系, frame=map), 供 Nav2 obstacle_layer 订阅
    state_.dynamic_obstacle_topic_ =
      declare_parameter<std::string>(
        "dynamic_obstacle_topic", "/cloud_dynamic_obstacles");
    // 动态障碍栅格图 (mono8: 0=动态障碍, 205=非动态障碍), 供网页绿色叠加
    state_.dynamic_obstacle_image_topic_ =
      declare_parameter<std::string>(
        "dynamic_obstacle_image_topic", "/realtime_pgm/image_dynamic");
    // 锁定后发布避障点云时是否并入"冻结的静态基准障碍" (默认 true = 现状)。
    //   置 false 则只标记当帧动态点: 可用来验证/消除"基准重贴 -> 障碍背后
    //   阴影清不掉 -> 长条红区"这条路径 (代价: Nav2 不再每帧重贴冻结障碍)。
    state_.dynamic_obstacle_mark_static_baseline_ =
      declare_parameter<bool>("dynamic_obstacle_mark_static_baseline", true);

    // ---- 锁定历史图后的位姿校正 (map->odom) ----
    // 锁定后以冻结历史图为基准做二维配准, 输出 map->odom 修正量并发布
    //   /pose_correction, 由 nav2_bridge.py 动态发布 map->odom。
    state_.pose_correction_topic_ =
      declare_parameter<std::string>("pose_correction_topic", "/pose_correction");
    state_.pose_correction_global_period_sec_ =
      declare_parameter<double>("pose_correction_global_period_sec", 1.0);
    state_.pose_correction_global_range_m_ =
      declare_parameter<double>("pose_correction_global_range_m", 15.0);
    state_.pose_correction_local_range_m_ =
      declare_parameter<double>("pose_correction_local_range_m", 1.0);
    state_.pose_correction_score_min_ =
      declare_parameter<double>("pose_correction_score_min", 0.12);
    state_.pose_correction_max_delta_m_ =
      declare_parameter<double>("pose_correction_max_delta_m", 0.3);
    // 时序滤波: EMA 平滑系数 (1 = 不平滑) 与滞回增益阈值
    //   (新解评分须比当前解高出该值才接受, 否则保持当前修正量)
    state_.pose_correction_ema_alpha_ =
      declare_parameter<double>("pose_correction_ema_alpha", 0.5);
    state_.pose_correction_score_gain_ =
      declare_parameter<double>("pose_correction_score_gain", 0.05);
    // 全局兜底搜索: 局部搜索连续失败达到该帧数才触发 ±15 m/±180° 全搜
    state_.pose_correction_global_trigger_fails_ =
      declare_parameter<int>("pose_correction_global_trigger_fails", 5);
    // 修正来源开关:
    //   true  = 本节点自带的 2D 栅格配准: 自己估计 /pose_correction 并发布,
    //           同时施加到整帧点云;
    //   false = 修正交由外部重定位节点 (relocalization_3d GICP) 承担:
    //           本节点不估计、不发布, 仅订阅外部 /pose_correction 并施加到
    //           点云 (动态障碍检测/绿色层/Nav2 点云均基于修正后点云)。
    state_.apply_pose_correction_ =
      declare_parameter<bool>("apply_pose_correction", false);

    // ---- 自过滤点云 (供 Nav2 obstacle_layer 的"清除射线") ----
    // nav2_params.yaml 里 pointcloud 观测源一直订阅 /cloud_self_filtered, 但本节点
    // 此前从未发布它 -> 该源空转, obstacle_layer 少了"用当前可见点云反推空闲空间"
    // 的能力, 导致 dynamic_obstacles 的 raytrace 清除覆盖不全 (旧红色区域残留)。
    // 这里把"车体自过滤后的完整当前帧点云"以 base_link 帧发布到该话题:
    //   - frame=base_link (而非 map): ObservationBuffer 对 PointCloud2 取传感器原点为
    //     点云坐标系原点, 只有 base_link 帧才能让清除射线从"雷达当前位置"射出。
    //     若发 map 帧, 射线起点退化成地图原点, 只能清掉原点->当前位置这条走廊。
    //   - 点坐标必须真实变换到 base_link 系 (见 publishSelfFilteredCloud)。绝不能把
    //     map 系数值谎报成 base_link 帧: Nav2 会再叠一次 base_link->global_frame 的 TF,
    //     相当于机器人位姿施加两次, 整张点云被搬到车体上并随航向旋转。
    state_.self_filtered_topic_ =
      declare_parameter<std::string>(
        "self_filtered_topic", "/cloud_self_filtered");
    // 自过滤点云发布频率 (Hz): 限频避免每帧 2 万点全量发布压垮 DDS/Nav2 变换。
    // <=0 表示不限频 (每收到一帧点云就发一帧)。
    state_.self_filtered_publish_rate_ =
      declare_parameter<double>("self_filtered_publish_rate", 10.0);
    // 每帧最大点数 (等间隔抽稀; <=0 表示不抽稀)
    state_.self_filtered_max_points_ =
      declare_parameter<int>("self_filtered_max_points", 6000);

    // ---- 清除射线点云 (让红色代价区域实时跟随绿色障碍消失) ----
    // nav2_params.yaml 里的 clear_ring 源只开 clearing / 不开 marking, 本节点
    // 每帧向它发一圈 base_link 系的稀疏点, 让 obstacle_layer 从车体原点向四周
    // 射出射线, 把绿色障碍消失后残留的旧红格清成空闲 (详见 publishClearRingCloud)。
    state_.clear_ring_topic_ =
      declare_parameter<std::string>(
        "clear_ring_topic", "/cloud_clear_ring");
    // 环上点数 (每 360/N 度一个): <=0 关闭该机制
    state_.clear_ring_points_ =
      declare_parameter<int>("clear_ring_points", 72);
    // 环半径 (m): 决定清除射线覆盖到车周多远; <=0 关闭
    state_.clear_ring_radius_ =
      declare_parameter<double>("clear_ring_radius", 1.2);

    // ---- 刷新历史累计图时整张清空 Nav2 红色代价区 ----
    // 网页"刷新累计图"只清空本节点的历史点云缓冲, 而红色代价区是 Nav2
    // obstacle_layer 自己维护的累积栅格 —— 两者不联动, 清完历史图后红区仍会
    // 残留旧障碍。这里在刷新历史图的同时, 调用 Nav2 的 ClearEntireCostmap 服务
    // 把局部/全局代价地图整张清空, 之后随新历史图从零重建 (与"刷新=重新建图"
    // 语义一致)。为 true 时生效。
    state_.clear_costmap_on_history_reset_ =
      declare_parameter<bool>("clear_costmap_on_history_reset", true);
    // Nav2 代价地图清空服务名 (与nav2_params.yaml/行为树里的服务名一致)
    state_.clear_local_costmap_service_ =
      declare_parameter<std::string>(
        "clear_local_costmap_service",
        "/local_costmap/clear_entirely_local_costmap");
    state_.clear_global_costmap_service_ =
      declare_parameter<std::string>(
        "clear_global_costmap_service",
        "/global_costmap/clear_entirely_global_costmap");

    // ---- 代价图周期性自动清理 (obstacle_layer 阴影残留的兜底) ----
    //   obstacle_layer 是累积栅格, 只有"清除射线"能擦格子; 射线打到障碍就停,
    //   所以障碍背后的径向阴影会永久残留成长条红区。这里在"车静止且未导航"时
    //   定期整体清一次 (行驶中不触发, 避免打断 local costmap 的避障连续性)。
    state_.costmap_auto_clear_enabled_ =
      declare_parameter<bool>("costmap_auto_clear_enabled", true);
    state_.costmap_auto_clear_period_ =
      declare_parameter<double>("costmap_auto_clear_period", 3.0);
    state_.costmap_auto_clear_move_eps_ =
      declare_parameter<double>("costmap_auto_clear_move_eps", 0.03);
    // 行驶中也按周期整清 (默认关 = 保持原有"仅静止才清"的行为)。
    //   打开后不再要求静止/未导航, 每 costmap_auto_clear_period_ 秒清一次,
    //   整清后障碍背后被遮挡的阴影格不会被重贴 -> 变回空闲, 不再残留红区。
    state_.costmap_auto_clear_while_moving_ =
      declare_parameter<bool>("costmap_auto_clear_while_moving", false);

    parameter_callback_handle_ =
      add_on_set_parameters_callback(
      std::bind(
        &RealtimePgmNode::parameterCallback,
        this,
        std::placeholders::_1));
    
    // 渲染结果同步发布为 mono8 图像, 供查看窗口显示
    state_.image_topic_ =
      declare_parameter<std::string>("image_topic", "/realtime_pgm/image");

    image_publisher_ =
      create_publisher<sensor_msgs::msg::Image>(state_.image_topic_, 1);

    // ---------------- 导航运动控制 (网页"开始运动"后按 Nav2 全局路径下发) ----------------
    // 下发话题: 每包 8 字节 uint8 数组, 与接收方 CAN_ID=0xFF 报文 Data[0..7] 一一对应
    //   [0] bit0 = control 运动使能 (0=停止 / 1=运动); bit1 = shoot 发射 (导航恒 0)
    //   [1] tar_yaw   高 8 位 (云台 yaw, 导航恒为 0)
    //   [2] tar_yaw   低 8 位
    //   [3] tar_pitch 高 8 位 (云台 pitch, 导航恒为 0)
    //   [4] tar_pitch 低 8 位
    //   [5] vx 高 8 位 | [6] 高 4 位 = vx 低 4 位
    //   [6] 低 4 位 = vy 高 4 位 | [7] = vy 低 8 位
    //   速度均为 12 位有符号量, 单位 1/200 m/s (接收方 /200.0f 还原)。
    //   vx: 车头前方为正; vy: 车辆左手边为正 (与网页绘制的橙色车体系一致)。
  //   速度矢量 (vx, vy) 的车体系定义为: x 轴 = 车辆前方, 由前方轴逆时针
  //   旋转 90 度得到 y 轴 (车辆左手边)。网页可视化坐标系时按同一约定绘制。
    //   !!! 注意: 雷达"头朝地面"倒装 (绕自身 X 轴转 180 度) 会把雷达的 Y 轴
    //   翻转到车辆右手边, 因此从雷达里程计投影出的横向分量是"右手边为正",
    //   下发前必须取反 (见 computeFollowCommand 步骤 5 的 left = -veh_right)。
    state_.motion_topic_ =
      declare_parameter<std::string>(
        "motion_topic", "/nav_motion_cmd");

    // 运动状态回显话题 (std_msgs/String JSON): 网页据此显示"运动: 未开始/进行中 +
    //   原因", 不再只能靠终端 WARN 判断为什么点了"开始运动"却不动。
    state_.motion_status_topic_ =
      declare_parameter<std::string>(
        "motion_status_topic", "/nav_motion_status");

    // 运动控制输入源: 雷达位姿里程计 + Nav2 路径
    state_.odom_topic_ =
      declare_parameter<std::string>("odom_topic", "/Odometry");
    state_.global_plan_topic_ =
      declare_parameter<std::string>("global_plan_topic", "/plan");
    // Nav2 局部路径 (controller_server 输出, 已含动态避障)。
    // 新鲜时优先跟随它, 超时则回退到全局路径 (见 motionTimerCallback)。
    state_.local_plan_topic_ =
      declare_parameter<std::string>("local_plan_topic", "/local_plan");
    state_.local_plan_timeout_ =
      declare_parameter<double>("local_plan_timeout", 0.5);

    state_.motion_control_ =
      declare_parameter<int>("motion_control", 1);
    state_.motion_vx_scale_ =
      declare_parameter<double>("motion_vx_scale", kMotionSpeedScale);
    state_.motion_vy_scale_ =
      declare_parameter<double>("motion_vy_scale", kMotionSpeedScale);
    state_.motion_rate_hz_ =
      declare_parameter<double>("motion_rate_hz", 100.0);

    // 路径跟随参数
    state_.motion_target_speed_ =
      declare_parameter<double>("motion_target_speed", 1.00);
    state_.motion_lookahead_ =
      declare_parameter<double>("motion_lookahead", 0.45);
    // 前视距离速度增益: L = L_min + k * V, 使 L/V 近似恒定 -> 横向误差一阶
    // 收敛时间常数 tau = L/V 恒定, 避免高速 tau 过小导致过冲 (S 型振荡)、
    // 低速 tau 过大导致贴线差。0 表示关闭自适应 (退回固定前视距离)。
    state_.motion_lookahead_speed_gain_ =
      declare_parameter<double>("motion_lookahead_speed_gain", 0.52);
    // 前视距离上限 (m): <= 0 表示不限制。防止高速时前视点过远而过弯切内弯。
    state_.motion_lookahead_max_ =
      declare_parameter<double>("motion_lookahead_max", 1.50);
    state_.motion_yaw_kp_ =
      declare_parameter<double>("motion_yaw_kp", 1.20);
    state_.motion_goal_tolerance_ =
      declare_parameter<double>("motion_goal_tolerance", 0.25);
    // 到达后的位置校验阈值 (m): 判定"到达"时, 除路径末端距离外, 还要复核
    //   "车体中心 -> 用户目标点 (state_.goal_x_/state_.goal_y_, 来自 /nav_goal_pose)" 的距离。
    //   超过该阈值说明只是到了 Nav2 路径末端 (Nav2 tolerance 会在目标 0.5 m 内
    //   就近找可行格, 末点可能偏离用户点的目标), 视为"校验不通过", 需用自建 A*
    //   从当前位置重新导航到目标。<= 0 表示关闭该校验 (仅看路径末端距离)。
    state_.motion_goal_check_tolerance_ =
      declare_parameter<double>("motion_goal_check_tolerance", 0.35);
    // 到达后位置校验失败时, 用自建 A* 重新导航的最大重试次数 (0 = 不重试)。
    state_.motion_goal_check_max_retry_ =
      declare_parameter<int>("motion_goal_check_max_retry", 2);
    state_.motion_max_lateral_ =
      declare_parameter<double>("motion_max_lateral", 0.0);
    // 全局路径新鲜度上限 (s): /plan 超过该时间没有更新, 就判定 Nav2 已停止
    // 重规划 (导航完成/中止/被取消), 立即停车, 不再按过期路径盲跑。
    // Nav2 正常导航时行为树会以 5 Hz 重规划, 因此 1.0 s 足够宽松;
    // <= 0 表示关闭该监督 (仅调试用)。
    state_.motion_plan_timeout_ =
      declare_parameter<double>("motion_plan_timeout", 1.0);
    // 减速起始距离 (m): <= 0 表示自动 —— 由目标速度决定 (= kSlowRadiusTime * 速度);
    // > 0 时为手动覆盖值
    state_.motion_slow_radius_ =
      declare_parameter<double>("motion_slow_radius", 0.0);
    state_.motion_min_speed_ =
      declare_parameter<double>("motion_min_speed", 0.08);
    state_.motion_base_to_lidar_x_ =
      declare_parameter<double>("motion_base_to_lidar_x", -0.239);
    state_.motion_base_to_lidar_y_ =
      declare_parameter<double>("motion_base_to_lidar_y", 0.158);

    // ---- 自建 A* 兜底规划器 ----
    // 动机: Nav2 的 /plan 在"车体起点落在障碍膨胀区内"时会规划失败并停止刷新,
    //   此时用节点内自建的 A* 重算一条 "从当前车体位置 -> Web 页面选定目标点"
    //   的路径 (含障碍邻近代价惩罚, 使路径远离障碍), 以 astar_speed 低速跟随它
    //   逃出障碍并继续前往目标。A* 失败时停车并保持重试 (每帧仍会重新规划)。
    //   Nav2 的 /plan 一旦恢复刷新, 立即切回跟随 Nav2 (Nav2 仍负责局部动态避障)。
    //   注意: 仅在 /plan 不可用 (过期/缺失) 时启用; 每帧在运动线程内重算。
    state_.astar_enabled_ =
      declare_parameter<bool>("astar_enabled", true);
    // A* 兜底路径的跟随速度 (m/s): <= 0 表示跟随 motion_target_speed (与 Nav2
    //   正常巡航速度保持一致, 避免"兜底时突然变慢"的顿挫); > 0 时为手动指定。
    state_.astar_speed_ =
      declare_parameter<double>("astar_speed", -1.0);
    // A* 路径硬性安全间距 (m): 障碍向外膨胀该半径后再规划, 这 2 段内被标为
    //   blocked, A* 绝不进入 -> "车体旋转轴中心 -> 障碍" 的硬性最小间距。
    //   与 Nav2 的 robot_radius 口径一致 (均为"车体中心 -> 障碍"), 统一取 0.50。
    state_.astar_inflate_radius_ =
      declare_parameter<double>("astar_inflate_radius", 0.50);
    // 障碍邻近代价惩罚权重: 栅格越靠近障碍, 代价越高, 引导 A* 走"远离障碍"的
    //   宽阔通路而非贴边。0 表示纯最短路 (只避障不惩罚)。对应"A* + 靠障碍代价惩罚"。
    state_.astar_obstacle_penalty_ =
      declare_parameter<double>("astar_obstacle_penalty", 0.8);
    // 障碍邻近代价影响范围 (m): 距障碍该范围内的栅格按线性衰减加代价 (越近越高),
    //   即"软性避让范围"。与 Nav2 的 inflation_radius 口径一致, 统一取 0.60。
    //   <= 0 表示不产生邻近代价 (等价于纯最短路)。
    state_.astar_cost_reach_ =
      declare_parameter<double>("astar_cost_reach", 0.60);
    // A* 路径点抽稀间距 (m): 规划出的栅格路径按弧长抽稀成较稀疏的路径点,
    //   便于 computeFollowCommand 的前视点推进; <= 0 表示不抽稀 (逐格保留)。
    state_.astar_path_spacing_ =
      declare_parameter<double>("astar_path_spacing", 0.15);
    // A* 重算最小间隔 (s): 运动线程以 motion_rate_hz (默认 100 Hz) 运行, 但整张
    //   栅格重建 + 膨胀 + 代价场 + A* 搜索在 40m×40m/0.05m (64 万格) 下成本很高,
    //   100 Hz 每帧重算会阻塞运动线程 -> 运动帧停发 (车会保持最后指令) -> 表现为
    //   失控。故这里做"限频 + 变化触发": 距上次规划不足该间隔时复用上一条路径,
    //   但满足下列任一条件强制立刻重算:
    //     (a) 车体中心较上次规划点移动超过 astar_replan_move_dist (m);
    //     (b) 距上次规划已超过该间隔 (时间兜底, 保证障碍更新能被吸收)。
    //   本参数即设为 (b) 的时间上限, <= 0 表示不限频 (真·每帧重算, 有卡顿风险)。
    state_.astar_replan_interval_ =
      declare_parameter<double>("astar_replan_interval", 0.20);
    // 触发 A* 重算的车体位移阈值 (m): 车移动超过该距离就立即重算 (与时间兜底二选一)。
    state_.astar_replan_move_dist_ =
      declare_parameter<double>("astar_replan_move_dist", 0.05);
    // Web 目标点话题 (geometry_msgs/PoseStamped, map 系): 由网页点击时发布,
    //   供 A* 兜底规划器作为终点。为空表示不订阅。
    state_.goal_pose_topic_ =
      declare_parameter<std::string>("goal_pose_topic", "/nav_goal_pose");
    // 自建 A* 路径发布话题 (nav_msgs/Path, map 系): 供网页用黄色叠加显示,
    //   便于确认兜底路径算得对不对。为空表示不发布。
    state_.astar_plan_topic_ =
      declare_parameter<std::string>("astar_plan_topic", "/astar_plan");

    // 一次性触发参数: 网页"开始运动"/"停止运动"按钮写入
    declare_parameter<bool>("start_motion", false);
    declare_parameter<bool>("stop_motion", false);

    // ---------------- 占点 (hold point) 行为 ----------------
    // 网页: 先点"选择占点位置"按钮进入选点态, 再点历史累计图上的目标位置,
    //   该点即"占点中心"。车辆自动前往并驻守该中心, 实时计算"障碍 -> 占点中心"
    //   的行进路线, 抢先用车体挡住该路线 (物理阻挡), 全程保持碰撞安全间距。
    //
    // 安全口径: 与当前导航完全一致 —— 车体旋转轴中心 -> 障碍的硬性最小间距
    //   复用 state_.astar_inflate_radius_ (默认 0.50 m, 与 Nav2 robot_radius 同口径),
    //   不再另设一套参数, 保证"占点不撞"与"导航不撞"是同一个判据。
    state_.hold_point_enabled_ =
      declare_parameter<bool>("hold_point_enabled", false);
    // 占点中心 (map 系, m): 网页点击后写入
    state_.hold_point_x_ = declare_parameter<double>("hold_point_x", 0.0);
    state_.hold_point_y_ = declare_parameter<double>("hold_point_y", 0.0);
    // 占点范围 (m): 半径内的障碍才算威胁, 范围外忽略。网页可动态调整。
    //   同时用于历史累计图上绘制占点圈, 便于确认作用范围。
    state_.hold_point_radius_ = declare_parameter<double>("hold_point_radius", 1.50);
    // 占点模式下的机动速度 (m/s): 拦截/回位均以该速度行进。
    //   <= 0 表示跟随 motion_target_speed (与正常巡航速度一致); > 0 时为手动指定。
    state_.hold_point_speed_ = declare_parameter<double>("hold_point_speed", -1.0);
    // 占点机动"接近目标点"的梯形减速起始距离 (m):
    //   < 0 -> 自动: 取常规导航减速距离的一半 (更短的减速段, 响应更快, 避免因
    //          控制/地图更新频率低而"刹不住"冲过站位点);
    //   = 0 -> 完全关闭减速 (全程巡航速度, 不推荐: 易冲过);
    //   > 0 -> 手动指定 (建议取一个远小于常规减速距离的值, 且 > 到点阈值)。
    state_.hold_point_slow_radius_ =
      declare_parameter<double>("hold_point_slow_radius", -1.0);
    // 拦截点站位间距系数: 车体中心停在"障碍 -> 占点中心"连线上距障碍
    //   k * state_.astar_inflate_radius_ 处 (>=1 保证硬性间距有余量; 越接近 1 越贴近敌人)
    state_.hold_point_standoff_scale_ =
      declare_parameter<double>("hold_point_standoff_scale", 1.10);
    // 回位死区 (m): 车体中心距占点中心小于该值且无威胁时不再微调, 避免抖动
    state_.hold_point_recenter_deadband_ =
      declare_parameter<double>("hold_point_recenter_deadband", 0.08);
    // 占点状态发布话题 JSON 格式 (std_msgs/String), 供网页轮询/展示
    state_.hold_point_status_topic_ =
      declare_parameter<std::string>(
      "hold_point_status_topic", "/hold_point_status");
    // 占点可视化话题 (nav_msgs/Path, map 系): 第 1 点=占点中心, 第 2 点=拦截点
    //   (无威胁时只有占点中心一个点), 供网页画圈/连线
    state_.hold_point_viz_topic_ =
      declare_parameter<std::string>(
      "hold_point_viz_topic", "/hold_point_viz");

    // ---------------- 追击 (chase) 模式 ----------------
    // 网页: 锁定历史累计图后, 点"选择追击目标"进入选点态, 再点历史图上的目标
    //   物体 -> 锁定距该点最近的障碍簇作为追击目标。此后每帧:
    //     1) 用最新点云重新定位目标 (最近障碍簇), 记录其 3D 点云/轨迹;
    //     2) 维持"车体中心到目标中心约 chase_radius (默认 1.0 m)"的环形跟随
    //        (太近则退、太远则进); 若车体与目标连线被障碍挡住, 则用 A* 绕开;
    //     3) 目标丢失 (搜索半径内找不到) 时直接停车, 等待其重新出现。
    //        (丢失后的重寻/搜索点逻辑已移除, 以后再实现)
    //   控制复用 motion_controller_->computeFollowCommand(与占点同一套纯方向跟踪)。
    //   安全口径与导航/占点一致: 硬性最小间距 = state_.astar_inflate_radius_。
    state_.chase_enabled_ =
      declare_parameter<bool>("chase_enabled", false);
    // 目标点击点 (map 系, m): 网页点击后写入, 用于首次锁定目标簇
    state_.chase_pick_x_ = declare_parameter<double>("chase_pick_x", 0.0);
    state_.chase_pick_y_ = declare_parameter<double>("chase_pick_y", 0.0);
    // 环形跟随半径 (m): 保持车体中心到目标中心约该距离 (太近退、太远进)
    state_.chase_radius_ = declare_parameter<double>("chase_radius", 1.0);
    // 环形死区 (m): 距目标 |d - state_.chase_radius_| 小于该值时不前后微调, 避免抖动
    state_.chase_deadband_ = declare_parameter<double>("chase_deadband", 0.15);
    // 追击机动速度 (m/s): <= 0 时跟随 state_.motion_target_speed_ (与正常巡航一致)
    state_.chase_speed_ = declare_parameter<double>("chase_speed", -1.0);
    // 目标锁定半径 (m): 点选处该半径内最近障碍簇才算命中, 避免误锁远处障碍
    state_.chase_lock_radius_ = declare_parameter<double>("chase_lock_radius", 1.0);
    // 目标重定位搜索半径 (m): 以上一帧目标位置为中心, 在该半径内找最近障碍簇
    //   作为本帧目标 (跟踪同一物体, 防止被周围障碍抢占)
    //   默认 5.0 m, 目标离开后重新进入该范围即可被重新捕获
    state_.chase_track_radius_ = declare_parameter<double>("chase_track_radius", 5.0);
    // 目标轨迹记录时长 (s) 与记录间隔 (s): 供回溯/网页展示
    state_.chase_track_history_sec_ =
      declare_parameter<double>("chase_track_history_sec", 30.0);
    state_.chase_track_record_interval_ =
      declare_parameter<double>("chase_track_record_interval", 0.2);
    // 追击状态发布话题 JSON (std_msgs/String), 供网页展示目标/状态
    state_.chase_status_topic_ =
      declare_parameter<std::string>(
      "chase_status_topic", "/chase_status");
    // 追击可视化话题 (nav_msgs/Path, map 系): 第 1 点=当前目标, 第 2 点=期望站位点
    state_.chase_viz_topic_ =
      declare_parameter<std::string>(
      "chase_viz_topic", "/chase_viz");
    // 目标轨迹发布话题 (nav_msgs/Path, map 系): 记录的历史轨迹, 供网页画线
    state_.chase_track_topic_ =
      declare_parameter<std::string>(
      "chase_track_topic", "/chase_track");

    motion_publisher_ =
      create_publisher<std_msgs::msg::UInt8MultiArray>(
      state_.motion_topic_, rclcpp::QoS(10));

    // ---------------- SocketCAN 直发 (运动中把同一帧写进 CAN 总线) ----------------
    // 打开后不再依赖任何外部桥接节点/脚本:
    //   运动线程算出 8 字节运动帧 -> 除发布 motion_topic 外, 同时 write() 到 can0。
    // 接口需先拉起:
    //   sudo ip link set can0 down
    //   sudo ip link set can0 type can bitrate 1000000
    //   sudo ip link set can0 up
    // 用 candump -t d can0,0FF:7FF 可看到本节点发出的报文。
    // 默认开启: 车体只吃 CAN 报文, 关掉就只剩 ROS 话题(车不会动)
    state_.can_enabled_ =
      declare_parameter<bool>("can_enabled", true);
    state_.can_interface_ =
      declare_parameter<std::string>("can_interface", "can0");
    state_.can_id_ = static_cast<canid_t>(
      declare_parameter<int>("can_id", 0xFF) & 0x7FF);
    state_.can_send_period_ms_ =
      declare_parameter<int>("can_send_period_ms", 10);

    // !!! 必须赋给成员 odom_subscription_: create_subscription 返回 shared_ptr,
    //   若只写 "create_subscription<>(...);" 而不赋值,返回的临时对象在该语句结束
    //   时即被析构 -> 订阅随即销毁 -> odomCallback 永远不触发 ->
    //   state_.odom_received_ 恒为 false -> s_.footprint() 恒为 valid=false ->
    //   车体点级过滤(filterVehicleFootprintPoints)与栅格扣框(clearVehicleFootprint)
    //   全部直接 return 0: 表现为"自过滤完全没生效、绿框内全是黑点、调
    //   self_filter_size 也没反应", 同时运动控制/占点/追击/A* 也会拿到 0 位姿。
    odom_subscription_ =
      create_subscription<nav_msgs::msg::Odometry>(
      state_.odom_topic_,
      rclcpp::SensorDataQoS(),
      std::bind(
        &RealtimePgmNode::odomCallback,
        this,
        std::placeholders::_1));

    plan_subscription_ =
      create_subscription<nav_msgs::msg::Path>(
      state_.global_plan_topic_,
      10,
      std::bind(
        &RealtimePgmNode::planCallback,
        this,
        std::placeholders::_1));

    local_plan_subscription_ =
      create_subscription<nav_msgs::msg::Path>(
      state_.local_plan_topic_,
      10,
      std::bind(
        &RealtimePgmNode::localPlanCallback,
        this,
        std::placeholders::_1));

    // Web 目标点: 网页点击目标时同时向该话题发一帧 map 系 PoseStamped,
    //   供自建 A* 兜底规划器作为终点 (Nav2 的 NavigateToPose 动作不暴露话题,
    //   本节点无法直接订阅, 故由网页额外发布一份)。
    if (!state_.goal_pose_topic_.empty()) {
      goal_pose_subscription_ =
        create_subscription<geometry_msgs::msg::PoseStamped>(
        state_.goal_pose_topic_,
        10,
        std::bind(
          &RealtimePgmNode::goalPoseCallback,
          this,
          std::placeholders::_1));
    }

    // 自建 A* 路径发布 (供网页黄色叠加显示)
    if (!state_.astar_plan_topic_.empty()) {
      astar_plan_publisher_ =
        create_publisher<nav_msgs::msg::Path>(state_.astar_plan_topic_, 1);
    }

    // 占点可视化 (nav_msgs/Path, map 系): 供网页画占点圈/中心/拦截连线
    if (!state_.hold_point_viz_topic_.empty()) {
      hold_point_viz_publisher_ =
        create_publisher<nav_msgs::msg::Path>(state_.hold_point_viz_topic_, 1);
    }

    // 占点状态发布 (JSON, std_msgs/String): 供网页展示当前威胁/拦截状态
    if (!state_.hold_point_status_topic_.empty()) {
      hold_point_status_publisher_ =
        create_publisher<std_msgs::msg::String>(state_.hold_point_status_topic_, 1);
    }

    // 追击可视化 (nav_msgs/Path, map 系): 第 1 点=当前目标, 第 2 点=期望站位点
    if (!state_.chase_viz_topic_.empty()) {
      chase_viz_publisher_ =
        create_publisher<nav_msgs::msg::Path>(state_.chase_viz_topic_, 1);
    }

    // 追击状态发布 (JSON, std_msgs/String): 供网页展示目标/丢失/搜索状态
    if (!state_.chase_status_topic_.empty()) {
      chase_status_publisher_ =
        create_publisher<std_msgs::msg::String>(state_.chase_status_topic_, 1);
    }

    // 目标历史轨迹发布 (nav_msgs/Path, map 系): 供网页画目标运动轨迹线
    if (!state_.chase_track_topic_.empty()) {
      chase_track_publisher_ =
        create_publisher<nav_msgs::msg::Path>(state_.chase_track_topic_, 1);
    }

    // 运动状态回显 (JSON, std_msgs/String): 网页显示"为什么没动/正在跟随什么"
    if (!state_.motion_status_topic_.empty()) {
      motion_status_publisher_ =
        create_publisher<std_msgs::msg::String>(state_.motion_status_topic_, 1);
    }

    createMotionTimer();

    // 代价图周期性自动清理: 1 Hz 巡检, 内部按"静止时长 ≥ 周期"决定是否真正清图。
    //   只读 odom/运动状态, 开销可忽略; 真正清图仅在车静止且未导航时发生。
    costmap_auto_clear_timer_ = create_wall_timer(
      std::chrono::milliseconds(1000),
      std::bind(&RealtimePgmNode::costmapAutoClearTick, this));

    // 降采样点云预览, 供网页查看器绘制可交互点云侧视图
    cloud_preview_publisher_ =
      create_publisher<sensor_msgs::msg::PointCloud2>(
      state_.cloud_preview_topic_, rclcpp::SensorDataQoS());

    // 持久化历史地图图像 (最近 history_duration 秒点云按帧投票累积)
    history_image_publisher_ =
      create_publisher<sensor_msgs::msg::Image>(state_.history_image_topic_, 1);

    // 动态障碍 (可变障碍): 点云给 Nav2 obstacle_layer, 栅格图给网页绿色叠加
    dynamic_obstacle_publisher_ =
      create_publisher<sensor_msgs::msg::PointCloud2>(
      state_.dynamic_obstacle_topic_, rclcpp::SensorDataQoS());
    dynamic_obstacle_image_publisher_ =
      create_publisher<sensor_msgs::msg::Image>(
      state_.dynamic_obstacle_image_topic_, 1);
    pose_correction_publisher_ =
      create_publisher<geometry_msgs::msg::PoseStamped>(
      state_.pose_correction_topic_, rclcpp::QoS(10));

    // 外部修正输入 (apply_pose_correction=false 时生效): 订阅外部重定位节点
    //   (如 reloc_3d GICP) 发布的 map->odom 修正量, 仅内部使用 (不转发/不发布)。
    //   内部 2D 模式下本节点是该话题的发布者, 回调直接 return 忽略回环消息。
    pose_correction_sub_ =
      create_subscription<geometry_msgs::msg::PoseStamped>(
      state_.pose_correction_topic_, rclcpp::QoS(10),
      [this](geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        if (state_.apply_pose_correction_) {
          return;
        }
        PoseCorrection c;
        quaternionToMatrix(
          msg->pose.orientation.x, msg->pose.orientation.y,
          msg->pose.orientation.z, msg->pose.orientation.w, c.r);
        c.t[0] = msg->pose.position.x;
        c.t[1] = msg->pose.position.y;
        c.t[2] = msg->pose.position.z;
        c.valid = true;
        std::lock_guard<std::mutex> lock(state_.pose_correction_mutex_);
        state_.pose_correction_ = c;
      });

    // 自过滤点云: 车体自过滤后的当前帧完整点云 (静态+动态), frame=base_link。
    // 供 Nav2 obstacle_layer 的 pointcloud 源开启 clearing 后做射线清除, 把旧红色
    // 残留格清成空闲 (动态障碍源只含"新出现的临时障碍", 点太少, 射线覆盖不足)。
    self_filtered_publisher_ =
      create_publisher<sensor_msgs::msg::PointCloud2>(
      state_.self_filtered_topic_, rclcpp::SensorDataQoS());

    // 清除射线点云: base_link 系一圈稀疏点, 供 nav2_params.yaml 里只开 clearing
    // 的 clear_ring 源做射线清除 (见 publishClearRingCloud)。
    clear_ring_publisher_ =
      create_publisher<sensor_msgs::msg::PointCloud2>(
      state_.clear_ring_topic_, rclcpp::SensorDataQoS());

    // Nav2 代价地图清空服务客户端: 刷新历史累计图时整张清空红区 (见
    // clearCostmaps)。服务端为同步实现, 故用异步调用 + 回调, 不阻塞渲染线程。

    cloud_subscription_ =
      create_subscription<sensor_msgs::msg::PointCloud2>(
      state_.cloud_topic_,
      rclcpp::SensorDataQoS(),
      std::bind(
        &RealtimePgmNode::cloudCallback,
        this,
        std::placeholders::_1));

    render_timer_ =
      create_wall_timer(
      std::chrono::milliseconds(state_.render_period_ms_),
      std::bind(
        &RealtimePgmNode::renderTimerCallback,
        this));

    warn_timer_ =
      create_wall_timer(
      std::chrono::seconds(5),
      [this]() {
        std::lock_guard<std::mutex> lock(state_.cloud_mutex_);
        if (!state_.received_cloud_) {
          RCLCPP_WARN(
            get_logger(),
            "尚未收到点云，请检查话题: %s",
            state_.cloud_topic_.c_str());
        }
      });

    RCLCPP_INFO(
      get_logger(),
      "实时 PGM 节点启动: topic=%s, output=%s, render_period=%d ms, "
      "cloud_preview=%s (max %d pts), history_image=%s (keep %.0f s, "
      "self_filtered=%s @%.1f Hz/max %d pts, CAN 直发=%s)",
      state_.cloud_topic_.c_str(),
      initial_config.output.c_str(),
      state_.render_period_ms_,
      state_.cloud_preview_topic_.c_str(),
      state_.cloud_preview_max_points_,
      state_.history_image_topic_.c_str(),
      initial_config.history_duration,
      state_.self_filtered_topic_.c_str(),
      state_.self_filtered_publish_rate_,
      state_.self_filtered_max_points_,
      state_.can_enabled_.load() ? "开" : "关");

    RCLCPP_INFO(
      get_logger(),
      "清除射线点云: topic=%s, 环点数=%d (每 %.0f° 一个), 半径=%.2f m%s",
      state_.clear_ring_topic_.c_str(),
      state_.clear_ring_points_,
      state_.clear_ring_points_ > 0 ? 360.0 / state_.clear_ring_points_ : 0.0,
      state_.clear_ring_radius_,
      (state_.clear_ring_points_ > 0 && state_.clear_ring_radius_ > 0.0) ?
      "" : " [已关闭]");

    RCLCPP_INFO(
      get_logger(),
      "刷新历史图清空代价区: %s, local=%s, global=%s",
      state_.clear_costmap_on_history_reset_ ? "开" : "关",
      state_.clear_local_costmap_service_.c_str(),
      state_.clear_global_costmap_service_.c_str());

    printConfig(initial_config);


    // ---------- io 层装配 (唯一接触 ROS 话题/服务/socket/文件的地方) ----------
    can_bus_ = std::make_unique<nav::io::CanBus>(
      get_logger(), get_clock(), state_.can_interface_, state_.can_id_, state_.can_send_period_ms_);

    nav::io::CloudPubParams cloud_params;
    cloud_params.preview_max_points = state_.cloud_preview_max_points_;
    cloud_params.self_filtered_publish_rate = state_.self_filtered_publish_rate_;
    cloud_params.self_filtered_max_points = state_.self_filtered_max_points_;
    cloud_params.clear_ring_points = state_.clear_ring_points_;
    cloud_params.clear_ring_radius = state_.clear_ring_radius_;
    cloud_params.mark_static_baseline =
      state_.dynamic_obstacle_mark_static_baseline_;

    cloud_pub_ = std::make_unique<nav::io::RosCloudPublisher>(
      get_clock(),
      cloud_preview_publisher_,
      self_filtered_publisher_,
      dynamic_obstacle_publisher_,
      clear_ring_publisher_);
    cloud_pub_->setParams(cloud_params);

    path_pub_ = std::make_unique<nav::io::RosPathPublisher>(
      get_clock(),
      astar_plan_publisher_,
      hold_point_viz_publisher_,
      hold_point_status_publisher_,
      chase_viz_publisher_,
      chase_status_publisher_,
      chase_track_publisher_);

    nav::io::MotionFrameParams motion_params;
    motion_params.vx_scale = state_.motion_vx_scale_;
    motion_params.vy_scale = state_.motion_vy_scale_;
    motion_params.control_value = state_.motion_control_;
    motion_params.can_enabled = state_.can_enabled_.load();

    motion_pub_ = std::make_unique<nav::io::RosMotionPublisher>(
      motion_publisher_, can_bus_.get());
    motion_pub_->setParams(motion_params);
    pose_pub_ = std::make_unique<nav::io::RosPosePublisher>(
      get_clock(), pose_correction_publisher_);

    nav2_client_ = std::make_unique<nav::io::Nav2ServiceClient>(
      *this,
      state_.clear_costmap_on_history_reset_,
      state_.clear_local_costmap_service_,
      state_.clear_global_costmap_service_);

    debug_log_ = std::make_unique<nav::io::DebugLogFile>(get_logger());
    debug_log_->init(
      state_.debug_log_enabled_, state_.debug_log_dir_,
      state_.debug_pcd_enabled_, state_.debug_pcd_max_files_);
    state_.debug_log_enabled_ = debug_log_->enabled();

    // ---------- tasks 层装配 (业务流程; 只依赖 state_ 与 io 对象, 不反向依赖 src) ----------
    dynamic_split_ = std::make_unique<nav::tasks::DynamicSplitter>(
      state_, get_logger(), get_clock());
    pose_corrector_ = std::make_unique<nav::tasks::PoseCorrector>(
      state_, get_logger(), get_clock(), *pose_pub_);
    debug_logger_ = std::make_unique<nav::tasks::DebugLogger>(
      state_, get_logger(), *debug_log_);
    cloud_pipeline_ = std::make_unique<nav::tasks::CloudPipeline>(
      state_, get_logger(), get_clock(),
      *dynamic_split_, *pose_corrector_, *debug_logger_, *cloud_pub_);
    map_io_ = std::make_unique<nav::tasks::MapIo>(
      state_, get_logger(), get_clock(),
      *cloud_pipeline_, *dynamic_split_, *nav2_client_);
    astar_planner_ = std::make_unique<nav::tasks::AstarPlanner>(
      state_, get_logger(), get_clock());
    motion_controller_ = std::make_unique<nav::tasks::MotionController>(
      state_, get_logger(), get_clock(), *motion_pub_);
    map_renderer_ = std::make_unique<nav::tasks::MapRenderer>(
      state_, get_logger(), get_clock(), *map_io_,
      image_publisher_, history_image_publisher_,
      dynamic_obstacle_image_publisher_);
    hold_point_task_ = std::make_unique<nav::tasks::HoldPointTask>(
      state_, get_logger(), get_clock(),
      *astar_planner_, *motion_controller_, *path_pub_);
    chase_task_ = std::make_unique<nav::tasks::ChaseTask>(
      state_, get_logger(), get_clock(),
      *astar_planner_, *motion_controller_, *path_pub_);
    // 职责: 构造函数装配区: 创建 6 个订阅 / 12 个发布器 / 2 个定时器 / 2 个服务客户端 / 参数回调句柄
  }
void RealtimePgmNode::printConfig(const Config & config)
  {
    RCLCPP_INFO(
      get_logger(),
      "当前配置: resolution=%.4f, zmin=%.3f, zmax=%.3f, dilate=%d, "
      "baseline_dilate=%d, self_filter_size=%.2f m",
      config.resolution,
      config.zmin,
      config.zmax,
      config.dilate,
      config.baseline_dilate,
      config.self_filter_size);

    RCLCPP_INFO(
      get_logger(),
      "地图范围: x=[%.2f, %.2f], y=[%.2f, %.2f]",
      config.xmin,
      config.xmax,
      config.ymin,
      config.ymax);

    RCLCPP_INFO(
      get_logger(),
      "历史地图: 保留 %.1f s, 最低命中帧数=%d, 每帧上限=%d, "
      "image=%s, 输出=%s",
      config.history_duration,
      config.history_min_hits,
      config.history_max_points_per_frame,
      state_.history_image_topic_.c_str(),
      config.history_output.c_str());

    RCLCPP_INFO(
      get_logger(),
      "位姿修正 (锁定历史图后生效): 来源=%s, topic=%s, 评分容差=基准膨胀+1 格, "
      "局部搜索 ±%.1f m / ±15° (步长 0.2 m) + 格级细化, "
      "全局兜底 ±%.1f m / ±180° (连续失败 %d 帧后触发, 最少间隔 %.1f s), "
      "分数阈值=%.2f, 单帧上限=%.2f m, EMA alpha=%.2f, 滞回增益=%.2f",
      state_.apply_pose_correction_ ?
        "本节点 2D 栅格配准 (估计并发布)" : "外部节点 (订阅 /pose_correction)",
      state_.pose_correction_topic_.c_str(),
      state_.pose_correction_local_range_m_,
      state_.pose_correction_global_range_m_,
      state_.pose_correction_global_trigger_fails_,
      state_.pose_correction_global_period_sec_,
      state_.pose_correction_score_min_,
      state_.pose_correction_max_delta_m_,
      state_.pose_correction_ema_alpha_,
      state_.pose_correction_score_gain_);

    RCLCPP_INFO(
      get_logger(),
      "导航运动控制: 下发话题=%s (CAN 0xFF 对应 8 字节: "
      "bit0=control/bit1=shoot/tar_yaw/tar_pitch/vx12/vy12), "
      "里程计=%s, 全局路径=%s (%.1f s 未更新即进入等待态%s), "
      "局部路径=%s (超时 %.2f s 后回退全局), "
      "目标速度=%.2f m/s, 前视距离=%.2f m "
      "(自适应增益=%.2f, 上限=%.2f m), "
      "到点阈值=%.2f m, 减速起始距离=%.2f m%s, 下发频率=%.1f Hz, "
      "到达校验=%s (阈值=%.2f m, 最多重试=%d 次), "
      "A*兜底=%s (跟随速度=%.2f m/s, 硬性间距=%.2f m, 软性避让范围=%.2f m, "
      "失败则停车并保持重试)",
      state_.motion_topic_.c_str(),
      state_.odom_topic_.c_str(),
      state_.global_plan_topic_.c_str(),
      state_.motion_plan_timeout_,
      state_.motion_plan_timeout_ > 0.0 ? "" : " [监督已关闭]",
      state_.local_plan_topic_.c_str(),
      state_.local_plan_timeout_,
      state_.motion_target_speed_,
      state_.motion_lookahead_,
      state_.motion_lookahead_speed_gain_,
      state_.motion_lookahead_max_,
      state_.motion_goal_tolerance_,
      nav::tools::effectiveSlowRadius(
        state_.motion_slow_radius_, state_.motion_target_speed_, state_.motion_goal_tolerance_),
      (state_.motion_slow_radius_ > 0.0) ? " (手动指定)" : " (由目标速度自动决定)",
      state_.motion_rate_hz_,
      (state_.motion_goal_check_tolerance_ > 0.0) ? "已开启" :
      "未开启 (motion_goal_check_tolerance<=0)",
      state_.motion_goal_check_tolerance_,
      state_.motion_goal_check_max_retry_,
      state_.astar_enabled_ ? "已开启" : "未开启 (astar_enabled=false)",
      nav::tools::resolveAstarSpeed(
        state_.astar_speed_, state_.motion_target_speed_),
      state_.astar_inflate_radius_,
      state_.astar_cost_reach_);

    RCLCPP_INFO(
      get_logger(),
      "SocketCAN 直发: %s, 接口=%s, ID=0x%03X, 限频周期=%d ms "
      "(candump -t d %s,%03X:7FF 查看)",
      state_.can_enabled_.load() ? "已开启" : "未开启 (can_enabled=false)",
      state_.can_interface_.c_str(),
      state_.can_id_,
      state_.can_send_period_ms_,
      state_.can_interface_.c_str(),
      state_.can_id_);
    // 职责: 把全部生效配置打印到日志 (含话题名与 CAN 状态)
  }
void RealtimePgmNode::createMotionTimer()
  {
    if (motion_timer_) {
      motion_timer_->cancel();
    }

    double rate = 100.0;
    {
      std::lock_guard<std::mutex> lock(state_.motion_mutex_);
      rate = state_.motion_rate_hz_;
    }

    const double period_ms = 1000.0 / std::max(1.0, rate);

    motion_timer_ = create_wall_timer(
      std::chrono::milliseconds(
        std::max(1, static_cast<int>(std::lround(period_ms)))),
      std::bind(&RealtimePgmNode::motionTimerCallback, this));
    // 职责: 按 state_.motion_rate_hz_ 取消并重建 wall timer (频率热改)
  }

// 参数热更新后把最新参数推给 io 发布器。
//   修复"参数显示更新成功但实际不生效": cloud_pub_/motion_pub_ 的 params 只在
//   构造时 setParams 注入过一次, 之后 ros2 param set 只改了 state_, 发布器仍用
//   旧值 —— 尤其 can_enabled: 热打开后依然不写 CAN, 让人误判"数据没下发"。
void RealtimePgmNode::refreshPublisherParams()
{
  if (cloud_pub_) {
    nav::io::CloudPubParams cloud_params;
    cloud_params.preview_max_points = state_.cloud_preview_max_points_;
    cloud_params.self_filtered_publish_rate = state_.self_filtered_publish_rate_;
    cloud_params.self_filtered_max_points = state_.self_filtered_max_points_;
    cloud_params.clear_ring_points = state_.clear_ring_points_;
    cloud_params.clear_ring_radius = state_.clear_ring_radius_;
    cloud_params.mark_static_baseline =
      state_.dynamic_obstacle_mark_static_baseline_;
    cloud_pub_->setParams(cloud_params);
  }

  if (motion_pub_) {
    nav::io::MotionFrameParams motion_params;
    motion_params.vx_scale = state_.motion_vx_scale_;
    motion_params.vy_scale = state_.motion_vy_scale_;
    motion_params.control_value = state_.motion_control_;
    motion_params.can_enabled = state_.can_enabled_.load();
    motion_pub_->setParams(motion_params);
  }
}

}  // namespace nav
