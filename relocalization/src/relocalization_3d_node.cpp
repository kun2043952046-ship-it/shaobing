// 3D 重定位节点 (GICP scan-to-map):
//   先验地图: 网页"锁定基准"时导出的 map_clouds.bin (RPGMCLD1 格式,
//     历史点云队列, 点已在 map 系)。本节点按 mtime 轮询, 文件被覆盖即
//     自动重载并重建配准目标 —— 重新锁定 = 重新导出 = 重定位重新开始。
//   配准: 当前帧 /cloud_registered (FAST-LIO odom 系) 对先验全图做 GICP,
//     直接得到 T_map_odom (与 2D 节点的 /pose_correction 语义一致:
//     p_map = R * p_odom + t)。降频运行 (rate_hz, 网页可热调)。
//   预裁剪: 每个猜测 (含 8 个 yaw 假设) 先把源点变换到 map 系, 只保留落在
//     先验图包围盒(+边距)内的点再参与 GICP。fitness 用的是 PCL
//     getFitnessScore() —— 对所有源点求均方最近邻距离、不截断, 图外/远处
//     点会把均值拉爆 (几十 m^2), 导致正确解也被门限误杀。
//   输出 (混合式): /pose_correction (PoseStamped, 与 2D 版格式一致,
//     网页/下游零改动) + map->odom TF + /relocalization_3d/fitness
//     (Float64, 置信度参考, 每次尝试都发)。
//   门控: enabled 参数 (网页锁定/解锁时同步设置)。禁用时发布一次恒等
//     修正, 使下游退回原始里程计。
//   先验地图格式: 按扩展名自动识别 —— .pcd 用 pcl::io 直接读取
//     (可用 stl2pcd.py 由官方场地 STL 采样生成, 不依赖实地建图),
//     其它扩展名按 RPGMCLD1 (网页导出的历史点云队列) 解析。
//   初始位姿: init_x / init_y / init_yaw 三个参数提供首次配准的基座
//     (默认原点), 供 AMCL 等粗定位模块在上电时注入; 收敛后沿用它跟踪。
//   已知限制: 未注入初始位姿时仍假设在先验地图原点附近 (多 yaw 假设只能
//     纠正朝向误差), 大位移绑架恢复待后续 ScanContext 全局检索补齐。

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <std_msgs/msg/float64.hpp>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/registration/gicp.h>
#include <pcl/search/kdtree.h>

#include <tf2_ros/transform_broadcaster.h>

using PointT = pcl::PointXYZ;
using CloudT = pcl::PointCloud<PointT>;

class Relocalization3DNode : public rclcpp::Node
{
public:
  Relocalization3DNode()
  : Node("relocalization_3d")
  {
    // ---- 输入 ----
    cloud_topic_ = declare_parameter<std::string>(
      "cloud_topic", "/cloud_registered");
    // ---- 先验地图 (mtime 轮询自动重载) ----
    prior_map_path_ = declare_parameter<std::string>(
      "prior_map_path", "/tmp/pgm_export/map_clouds.bin");
    map_poll_period_sec_ = declare_parameter<double>(
      "map_poll_period_sec", 1.0);
    // ---- 门控 / 频率 ----
    enabled_ = declare_parameter<bool>("enabled", false);
    rate_hz_ = declare_parameter<double>("rate_hz", 2.0);
    // ---- 点云预处理 ----
    source_voxel_ = declare_parameter<double>("source_voxel", 0.2);
    target_voxel_ = declare_parameter<double>("target_voxel", 0.2);
    source_max_points_ = declare_parameter<int>("source_max_points", 8000);
    // ---- 源点云按先验图范围预裁剪 ----
    //   猜测位姿把源点投到 map 系, 只保留落在先验图包围盒(+边距)内的点。
    //   理由: fitness 口径是"全部源点均方最近邻距离"(PCL getFitnessScore 无
    //   截断), 图外点 (5~20 m, 平方 25~400) 会主导均值 -> 必然超门限被拒。
    //   对每个 yaw 假设分别裁剪 (各猜测对应的可视区域不同)。
    source_crop_enable_ = declare_parameter<bool>("source_crop_enable", true);
    source_crop_xy_margin_ = declare_parameter<double>(
      "source_crop_xy_margin", 0.5);
    source_crop_z_margin_ = declare_parameter<double>(
      "source_crop_z_margin", 0.3);
    // 裁剪后点数下限: 低于此值视为猜测落在图外, 该假设直接跳过
    source_crop_min_points_ = declare_parameter<int>(
      "source_crop_min_points", 200);
    // ---- 选解评分: 统一口径 + 先验罚项 ----
    //   评分 = 全点截断均方(分母固定) + w_pos*|Δxy| + w_yaw*|Δyaw|(deg)
    //   先验锚点 = init_x/init_y/init_yaw。薄板/矩形先验图存在 180° 镜像与
    //   多个近似极小, 单看配准残差会选到 -45°、-87° 这类错解; 罚项把结果
    //   拉回发车点附近 (实测: 0.2 / 0.004 时 8 假设会选回 init 附近的解)。
    score_prior_pos_weight_ = declare_parameter<double>(
      "score_prior_pos_weight", 0.2);
    score_prior_yaw_weight_ = declare_parameter<double>(
      "score_prior_yaw_weight", 0.004);
    // ---- GICP ----
    gicp_max_corr_dist_ = declare_parameter<double>(
      "gicp_max_corr_dist", 2.0);
    gicp_max_iter_ = declare_parameter<int>("gicp_max_iter", 50);
    // 接受门限: fitness (均方对应距离) 超过即拒绝本次结果
    gicp_fitness_max_ = declare_parameter<double>("gicp_fitness_max", 1.0);
    // 单次修正跳变上限 (m): 防止误匹配把位姿搬飞
    correction_max_delta_m_ = declare_parameter<double>(
      "correction_max_delta_m", 1.0);
    // EMA 平滑系数 (1 = 不平滑)
    ema_alpha_ = declare_parameter<double>("ema_alpha", 0.5);
    // ---- 初始位姿猜测 (上电 / 全局定位交接时注入) ----
    // 只在 need_init_ 的首次配准生效: 以 (init_x, init_y, init_yaw) 为基座
    // 叠加 8 个 yaw 假设做 GICP; 收敛后沿用结果跟踪, 不再使用这三个参数
    init_x_ = declare_parameter<double>("init_x", 0.0);
    init_y_ = declare_parameter<double>("init_y", 0.0);
    init_yaw_ = declare_parameter<double>("init_yaw", 0.0);
    // 先验图加载后(锁定)是否先按 init_* 发布一版临时修正: 现场场地与先验图
    //   存在差异(如场地无围墙)时 GICP 可能长期不收敛, 此时至少让网页/Nav2 的
    //   位姿停在正确的发车位姿, 而不是停在场地图原点。收敛后会被真实解覆盖。
    publish_init_guess_ = declare_parameter<bool>("publish_init_guess", true);
    // ---- 输出 ----
    pose_correction_topic_ = declare_parameter<std::string>(
      "pose_correction_topic", "/pose_correction");
    fitness_topic_ = declare_parameter<std::string>(
      "fitness_topic", "/relocalization_3d/fitness");
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    odom_frame_ = declare_parameter<std::string>(
      "odom_frame", "camera_init");
    broadcast_tf_ = declare_parameter<bool>("broadcast_tf", true);

    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      cloud_topic_, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::PointCloud2::SharedPtr msg) {
        CloudT::Ptr cloud(new CloudT);
        pcl::fromROSMsg(*msg, *cloud);
        std::lock_guard<std::mutex> lock(cloud_mutex_);
        latest_cloud_ = cloud;
      });

    correction_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
      pose_correction_topic_, 10);
    fitness_pub_ = create_publisher<std_msgs::msg::Float64>(
      fitness_topic_, 10);
    tf_broadcaster_ =
      std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    map_poll_timer_ = create_wall_timer(
      std::chrono::duration<double>(map_poll_period_sec_),
      [this]() { pollPriorMap(); });
    recreateAlignTimer();

    param_cb_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & params) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        bool init_updated = false;
        for (const auto & p : params) {
          if (p.get_name() == "enabled") {
            setEnabled(p.as_bool());
          } else if (p.get_name() == "rate_hz") {
            rate_hz_ = std::max(0.1, p.as_double());
            recreate_align_requested_ = true;
          } else if (p.get_name() == "prior_map_path") {
            prior_map_path_ = p.as_string();
            known_mtime_.reset();
          } else if (p.get_name() == "gicp_fitness_max") {
            gicp_fitness_max_ = p.as_double();
          } else if (p.get_name() == "correction_max_delta_m") {
            correction_max_delta_m_ = p.as_double();
          } else if (p.get_name() == "ema_alpha") {
            ema_alpha_ = p.as_double();
          } else if (p.get_name() == "publish_init_guess") {
            publish_init_guess_ = p.as_bool();
            // 关掉后不再补发临时修正; 打开则允许下一次初始化重新发布
            if (publish_init_guess_) {
              init_guess_published_ = false;
            }
          } else if (p.get_name() == "source_crop_enable") {
            source_crop_enable_ = p.as_bool();
          } else if (p.get_name() == "source_crop_xy_margin") {
            source_crop_xy_margin_ = std::max(0.0, p.as_double());
          } else if (p.get_name() == "source_crop_z_margin") {
            source_crop_z_margin_ = std::max(0.0, p.as_double());
          } else if (p.get_name() == "source_crop_min_points") {
            source_crop_min_points_ = std::max(1, static_cast<int>(
              p.as_int()));
          } else if (p.get_name() == "score_prior_pos_weight") {
            score_prior_pos_weight_ = std::max(0.0, p.as_double());
          } else if (p.get_name() == "score_prior_yaw_weight") {
            score_prior_yaw_weight_ = std::max(0.0, p.as_double());
          } else if (p.get_name() == "init_x") {
            init_x_ = p.as_double();
            init_updated = true;
          } else if (p.get_name() == "init_y") {
            init_y_ = p.as_double();
            init_updated = true;
          } else if (p.get_name() == "init_yaw") {
            init_yaw_ = p.as_double();
            init_updated = true;
          }
        }
        // init_* 改动: 立即重新初始化 (重跑 8 个 yaw 假设), 并立刻按新位姿
        //   发一版临时修正。网页"应用"一次下发三项, 这里合并成一次动作。
        if (init_updated) {
          {
            std::lock_guard<std::mutex> lock(map_mutex_);
            need_init_ = true;
          }
          init_guess_published_ = false;
          if (enabled_) {
            publishInitGuess();
          }
          RCLCPP_INFO(
            get_logger(),
            "init 位姿已热改并重新初始化: (% .3f, % .3f, % .1f deg)"
            " -> 下次配准重跑 8 个 yaw 假设",
            init_x_, init_y_, init_yaw_ * 180.0 / M_PI);
        }
        return result;
      });

    RCLCPP_INFO(
      get_logger(),
      "3D 重定位节点启动: 先验地图 %s (mtime 轮询 %.1fs), "
      "配准频率 %.2f Hz, init=(%.2f, %.2f, %.1f deg), "
      "等待 enabled=true (网页锁定基准)",
      prior_map_path_.c_str(), map_poll_period_sec_, rate_hz_,
      init_x_, init_y_, init_yaw_ * 180.0 / M_PI);
  }

private:
  // ---------------- 先验地图: mtime 轮询 + RPGMCLD1 加载 ----------------

  void pollPriorMap()
  {
    std::error_code ec;
    if (!std::filesystem::exists(prior_map_path_, ec)) {
      return;
    }
    const auto mtime =
      std::filesystem::last_write_time(prior_map_path_, ec);
    if (ec) {
      return;
    }
    if (known_mtime_ && *known_mtime_ == mtime) {
      return;   // 文件未变
    }
    if (loadPriorMap(prior_map_path_)) {
      known_mtime_ = mtime;
    }
  }

  // RPGMCLD1: magic(8B) | uint32 帧数 | 每帧 { double 时间戳;
  //   uint32 点数; 点数 * 3 * float32 (x,y,z, 已是 map 系) }
  bool loadPriorMap(const std::string & path)
  {
    // 按扩展名分派:
    //   .pcd / .ply 等 → 通用点云（stl2pcd.py 合成的先验图，点已在 map 系）
    //   其它           → RPGMCLD1（网页导出的历史点云队列）
    std::string ext = std::filesystem::path(path).extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);

    CloudT::Ptr merged(new CloudT);
    if (ext == ".pcd") {
      if (pcl::io::loadPCDFile<PointT>(path, *merged) != 0 || merged->empty()) {
        RCLCPP_WARN(get_logger(), "PCD 先验地图加载失败: %s", path.c_str());
        return false;
      }
      RCLCPP_INFO(
        get_logger(), "先验地图(PCD) 已读取: %zu 点 (%s)",
        merged->size(), path.c_str());
    } else {
      std::ifstream file(path, std::ios::binary);
      if (!file) {
        RCLCPP_WARN(get_logger(), "先验地图打不开: %s", path.c_str());
        return false;
      }
      char magic[8];
      file.read(magic, 8);
      if (!file.good() || std::memcmp(magic, "RPGMCLD1", 8) != 0) {
        RCLCPP_WARN(get_logger(), "先验地图格式不匹配: %s", path.c_str());
        return false;
      }
      uint32_t frame_count = 0;
      file.read(reinterpret_cast<char *>(&frame_count), 4);
      if (!file.good() || frame_count == 0 || frame_count > 100000) {
        RCLCPP_WARN(get_logger(), "先验地图帧数异常: %u", frame_count);
        return false;
      }

      merged->reserve(frame_count * 2000);
    for (uint32_t f = 0; f < frame_count; ++f) {
      double stamp = 0.0;
      uint32_t n = 0;
      file.read(reinterpret_cast<char *>(&stamp), 8);
      file.read(reinterpret_cast<char *>(&n), 4);
      if (!file.good() || n > 1000000) {
        RCLCPP_WARN(get_logger(), "先验地图第 %u 帧损坏, 中止加载", f);
        return false;
      }
      std::vector<float> xyz(n * 3);
      file.read(reinterpret_cast<char *>(xyz.data()), n * 3 * 4);
      if (!file.good()) {
        RCLCPP_WARN(get_logger(), "先验地图第 %u 帧数据不完整", f);
        return false;
      }
      for (uint32_t i = 0; i < n; ++i) {
        merged->emplace_back(xyz[i * 3], xyz[i * 3 + 1], xyz[i * 3 + 2]);
      }
    }
    }   // end else: RPGMCLD1

    CloudT::Ptr target(new CloudT);
    pcl::VoxelGrid<PointT> voxel;
    voxel.setLeafSize(
      static_cast<float>(target_voxel_), static_cast<float>(target_voxel_),
      static_cast<float>(target_voxel_));
    voxel.setInputCloud(merged);
    voxel.filter(*target);
    if (target->size() < 500) {
      RCLCPP_WARN(
        get_logger(), "先验地图点数过少 (%zu), 暂不使用", target->size());
      return false;
    }

    // 先验图包围盒 (map 系): 源点云预裁剪的范围来源
    Eigen::Vector3f map_lo = Eigen::Vector3f::Constant(
      std::numeric_limits<float>::max());
    Eigen::Vector3f map_hi = Eigen::Vector3f::Constant(
      -std::numeric_limits<float>::max());
    for (const auto & p : target->points) {
      map_lo = map_lo.cwiseMin(Eigen::Vector3f(p.x, p.y, p.z));
      map_hi = map_hi.cwiseMax(Eigen::Vector3f(p.x, p.y, p.z));
    }

    // 目标图 KD 树: 选解评分要对全部源点求最近邻 (不受裁剪影响)
    pcl::search::KdTree<PointT>::Ptr tree(new pcl::search::KdTree<PointT>);
    tree->setInputCloud(target);

    {
      std::lock_guard<std::mutex> lock(map_mutex_);
      target_cloud_ = target;
      target_tree_ = tree;
      map_ready_ = true;
      need_init_ = true;   // 新地图 -> 下次配准走多 yaw 初始化
      init_guess_published_ = false;   // 新地图允许重新发布一次临时修正
      map_min_ = map_lo;
      map_max_ = map_hi;
      map_bbox_valid_ = target->size() > 0;
    }
    RCLCPP_INFO(
      get_logger(),
      "先验地图已加载: %zu 点(原始) -> %zu 点(体素 %.2f m), "
      "包围盒 x[%.2f,%.2f] y[%.2f,%.2f] z[%.2f,%.2f]",
      merged->size(), target->size(), target_voxel_,
      map_lo.x(), map_hi.x(), map_lo.y(), map_hi.y(),
      map_lo.z(), map_hi.z());
    return true;
  }

  // ---------------- 门控 ----------------

  // 以 init_* (发车点位姿) 发布一版"临时修正": GICP 尚未收敛/尚未开始时, 也让
  //   下游位姿先落在发车位, 而不是停在地图中心。不置 has_correction_: 仍视为
  //   "尚未收敛", 之后首次成功的配准直接采用真实解, 不被跳变保护(1 m)拦截,
  //   也不参与 EMA 平滑。
  //   返回是否真的发布 (参数关闭 / 本次已发过 / 先验图未就绪 时不发)。
  bool publishInitGuess()
  {
    if (!publish_init_guess_ || init_guess_published_) {
      return false;
    }

    {
      std::lock_guard<std::mutex> lock(map_mutex_);
      if (!map_ready_) {
        return false;   // 先验图未就绪, 由 alignOnce 兜底发布
      }
    }

    corr_x_ = init_x_;
    corr_y_ = init_y_;
    corr_z_ = 0.0;
    corr_yaw_ = init_yaw_;
    init_guess_published_ = true;
    publishCorrection(get_clock()->now());
    RCLCPP_INFO(
      get_logger(),
      "已发布初始位姿临时修正: map->odom=(%.2f, %.2f, %.1f deg)"
      " (GICP 尚未收敛, 收敛后自动覆盖)",
      corr_x_, corr_y_, corr_yaw_ * 180.0 / M_PI);
    return true;
  }

  void setEnabled(bool value)
  {
    if (value == enabled_) {
      return;
    }
    enabled_ = value;
    if (!enabled_) {
      // 禁用: 发布一次恒等修正, 让下游退回原始里程计
      corr_x_ = corr_y_ = corr_z_ = corr_yaw_ = 0.0;
      has_correction_ = false;
      publishCorrection(get_clock()->now());
      RCLCPP_INFO(get_logger(), "3D 重定位已停用 (解锁), 输出恒等修正");
    } else {
      // 锁定: 立刻按 init_* 发布一版临时修正, 不等点云、不等配准周期。
      //   每次锁定 (enabled 0->1) 都重新发一次, 使位姿回到发车位;
      //   若此刻先验图尚未加载完, 由 alignOnce 在地图就绪后兜底补发。
      init_guess_published_ = false;
      publishInitGuess();
      RCLCPP_INFO(get_logger(), "3D 重定位已启用 (锁定)");
    }
  }

  // ---------------- 配准 ----------------

  void recreateAlignTimer()
  {
    align_timer_.reset();
    align_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / std::max(0.1, rate_hz_)),
      [this]() { alignOnce(); });
  }

  void alignOnce()
  {
    if (recreate_align_requested_) {
      recreate_align_requested_ = false;
      recreateAlignTimer();
      return;
    }
    if (!enabled_) {
      return;
    }

    CloudT::Ptr source;
    {
      std::lock_guard<std::mutex> lock(cloud_mutex_);
      source = latest_cloud_;
    }
    {
      std::lock_guard<std::mutex> lock(map_mutex_);
      if (!map_ready_) {
        return;
      }
    }
    if (!source || source->empty()) {
      return;
    }

    // 预处理: 体素降采样 + 点数上限 (stride)
    CloudT::Ptr filtered(new CloudT);
    pcl::VoxelGrid<PointT> voxel;
    voxel.setLeafSize(
      static_cast<float>(source_voxel_), static_cast<float>(source_voxel_),
      static_cast<float>(source_voxel_));
    voxel.setInputCloud(source);
    voxel.filter(*filtered);
    const size_t cap = static_cast<size_t>(std::max(100, source_max_points_));
    if (filtered->size() > cap) {
      CloudT::Ptr capped(new CloudT);
      capped->reserve(cap);
      const size_t stride = (filtered->size() + cap - 1) / cap;
      for (size_t i = 0; i < filtered->size(); i += stride) {
        capped->push_back((*filtered)[i]);
      }
      filtered = capped;
    }

    // 初始猜测: 沿用上次接受的修正; 新地图初始化时叠加 8 个 yaw 假设
    //   (只能纠正朝向误差, 大位移绑架恢复待 ScanContext 补齐)
    bool init_mode;
    {
      std::lock_guard<std::mutex> lock(map_mutex_);
      init_mode = need_init_;
    }
    std::vector<double> yaw_guesses;
    if (init_mode) {
      for (int k = 0; k < 8; ++k) {
        yaw_guesses.push_back(k * M_PI_4);
      }
    } else {
      yaw_guesses.push_back(0.0);
    }
    // 初始化时以 init_* 为基座（外部注入的粗定位/先验位姿），跟踪时沿用上次修正
    const double base_x = init_mode ? init_x_ : corr_x_;
    const double base_y = init_mode ? init_y_ : corr_y_;
    const double base_z = init_mode ? 0.0 : corr_z_;
    const double base_yaw = init_mode ? init_yaw_ : corr_yaw_;

    // 兜底: 锁定瞬间若先验图尚未就绪(或节点启动时 enabled 已是 true), 在初始化
    //   阶段的首个配准周期补发一次; 若 setEnabled 时已经发过则直接返回。
    //   场地实景与先验图存在差异 (如现场无围墙) 时 GICP 可能长期不收敛, 至少让
    //   下游位姿落在发车位, 而不是里程计原点(地图中心)。可用
    //   publish_init_guess=false 关闭 (例如不希望未经配准的位姿被下游当真)。
    if (init_mode) {
      publishInitGuess();
    }

    Eigen::Matrix4f best_tf = Eigen::Matrix4f::Identity();
    double best_fitness = std::numeric_limits<double>::max();
    double best_score = std::numeric_limits<double>::max();
    double best_dxy = 0.0, best_dyaw_deg = 0.0;   // 与 init 的偏差 (日志用)
    bool converged = false;
    size_t used_points = 0;        // 最近一次参与配准的源点数 (日志用)
    size_t crop_skipped = 0;       // 裁剪后点数不足而被跳过的假设数
    for (const double dyaw : yaw_guesses) {
      Eigen::Matrix4f guess = makeTf(base_x, base_y, base_z, base_yaw + dyaw);
      // 源点云预裁剪: 用本次猜测把源点投到 map 系, 只保留落在先验图包围盒
      //   (+边距)内且仍以 odom 系原始坐标保存的点 —— fitness 是全点均方
      //   最近邻距离, 图外点会主导均值 (见 fitness 计算处的说明)。
      CloudT::Ptr source_in = filtered;
      if (source_crop_enable_) {
        source_in = cropSourceToMapExtent(filtered, guess);
        if (static_cast<int>(source_in->size()) < source_crop_min_points_) {
          ++crop_skipped;
          continue;
        }
      }
      CloudT aligned;
      pcl::GeneralizedIterativeClosestPoint<PointT, PointT> gicp;
      gicp.setMaximumIterations(gicp_max_iter_);
      gicp.setMaxCorrespondenceDistance(gicp_max_corr_dist_);
      gicp.setTransformationEpsilon(1e-4);
      gicp.setInputSource(source_in);
      {
        std::lock_guard<std::mutex> lock(map_mutex_);
        gicp.setInputTarget(target_cloud_);
      }
      gicp.align(aligned, guess);
      used_points = source_in->size();   // 日志: 最近一次尝试的源点数
      if (!gicp.hasConverged()) {
        continue;
      }
      // fitness 只统计"裁剪子集", 分子分母都随假设变化 -> 不能用来选解
      //   (保留点越少的假设越容易得低分, 曾因此选中 -45° 错解)。
      //   选解改用统一口径评分: 全部源点的截断均方 + 先验罚项(锚点 = init_*)。
      const Eigen::Matrix4f tf = gicp.getFinalTransformation();
      const double fitness = gicp.getFitnessScore();
      const double fit_trunc = truncMeanSq(filtered, tf);
      double nx, ny, nz, nyaw;
      decomposeTf(tf, nx, ny, nz, nyaw);
      const double dxy = std::hypot(nx - init_x_, ny - init_y_);
      const double dyaw_deg = std::fabs(wrapAngle(nyaw - init_yaw_)) *
        180.0 / M_PI;
      const double score = fit_trunc +
        score_prior_pos_weight_ * dxy + score_prior_yaw_weight_ * dyaw_deg;
      if (score < best_score) {
        best_score = score;
        best_fitness = fitness;
        best_dxy = dxy;
        best_dyaw_deg = dyaw_deg;
        best_tf = tf;
        converged = true;
      }
    }

    if (source_crop_enable_ && crop_skipped == yaw_guesses.size()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 3000,
        "源点云预裁剪后点数不足 (%d 点下限): 所有猜测均落在先验图范围外, "
        "本次不配准 —— 检查 init_x/init_y 或地图范围",
        source_crop_min_points_);
    }

    // 置信度话题: 每次尝试都发 (未收敛发 -1), 网页可据此时实观察
    std_msgs::msg::Float64 fitness_msg;
    fitness_msg.data = converged ? best_fitness : -1.0;
    fitness_pub_->publish(fitness_msg);

    if (!converged || best_fitness > gicp_fitness_max_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 3000,
        "GICP 配准被拒绝: %s fitness=%.3f (门限 %.3f, 裁剪后 %zu 点, "
        "score=%.3f, 距 init %.2f m / %.1f deg)",
        converged ? "fitness 超门限," : "未收敛,", best_fitness,
        gicp_fitness_max_, used_points, best_score, best_dxy, best_dyaw_deg);
      return;
    }

    double nx, ny, nz, nyaw;
    decomposeTf(best_tf, nx, ny, nz, nyaw);

    // 跳变保护: 与上次修正差超门限则拒绝 (初始化阶段豁免)
    if (!init_mode && has_correction_) {
      const double jump = std::hypot(nx - corr_x_, ny - corr_y_);
      if (jump > correction_max_delta_m_) {
        RCLCPP_WARN(
          get_logger(),
          "修正跳变 %.2f m 超门限 %.2f m, 拒绝本次 (%.2f,%.2f)->(%.2f,%.2f)",
          jump, correction_max_delta_m_, corr_x_, corr_y_, nx, ny);
        return;
      }
    }

    // EMA 平滑 (初始化直接采用, 不做平滑)
    if (init_mode || !has_correction_) {
      corr_x_ = nx; corr_y_ = ny; corr_z_ = nz; corr_yaw_ = nyaw;
    } else {
      const double a = std::min(1.0, std::max(0.0, ema_alpha_));
      corr_x_ += a * (nx - corr_x_);
      corr_y_ += a * (ny - corr_y_);
      corr_z_ += a * (nz - corr_z_);
      corr_yaw_ += a * wrapAngle(nyaw - corr_yaw_);
    }
    has_correction_ = true;
    {
      std::lock_guard<std::mutex> lock(map_mutex_);
      need_init_ = false;
    }

    publishCorrection(get_clock()->now());
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 3000,
      "3D 配准成功: fitness=%.3f (裁剪后 %zu 点), score=%.3f, "
      "距 init %.2f m / %.1f deg, map->odom=(%.2f, %.2f, %.1f deg)%s",
      best_fitness, used_points, best_score, best_dxy, best_dyaw_deg,
      corr_x_, corr_y_, corr_yaw_ * 180.0 / M_PI,
      init_mode ? " [初始化]" : "");
  }

  // ---------------- 输出 ----------------

  void publishCorrection(const rclcpp::Time & stamp)
  {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = stamp;
    pose.header.frame_id = map_frame_;
    pose.pose.position.x = corr_x_;
    pose.pose.position.y = corr_y_;
    pose.pose.position.z = corr_z_;
    pose.pose.orientation.z = std::sin(corr_yaw_ * 0.5);
    pose.pose.orientation.w = std::cos(corr_yaw_ * 0.5);
    correction_pub_->publish(pose);

    if (broadcast_tf_) {
      geometry_msgs::msg::TransformStamped tf;
      tf.header.stamp = stamp;
      tf.header.frame_id = map_frame_;
      tf.child_frame_id = odom_frame_;
      tf.transform.translation.x = corr_x_;
      tf.transform.translation.y = corr_y_;
      tf.transform.translation.z = corr_z_;
      tf.transform.rotation = pose.pose.orientation;
      tf_broadcaster_->sendTransform(tf);
    }
  }

  // ---------------- 小工具 ----------------

  // 统一口径的配准质量: 全部源点 (不受预裁剪影响) 的截断均方最近邻距离。
  //   单点平方距离上限 = gicp_max_corr_dist^2 (图外/无对应点按上限计罚),
  //   分母固定 = 源点数 -> 各 yaw 假设可直接比较, 不会被"裁剪子集大小"带偏。
  double truncMeanSq(const CloudT::Ptr & src, const Eigen::Matrix4f & tf)
  {
    if (!src || src->empty()) {
      return std::numeric_limits<double>::max();
    }
    const double cap = std::max(0.1, gicp_max_corr_dist_);
    const double cap2 = cap * cap;
    double sum = 0.0;
    size_t n = 0;
    pcl::Indices idx(1);
    std::vector<float> d2(1);
    std::lock_guard<std::mutex> lock(map_mutex_);
    if (!target_tree_) {
      return std::numeric_limits<double>::max();
    }
    for (const auto & p : src->points) {
      const Eigen::Vector4f v(p.x, p.y, p.z, 1.0f);
      const Eigen::Vector4f q = tf * v;
      if (!std::isfinite(q.x()) || !std::isfinite(q.y()) ||
        !std::isfinite(q.z()))
      {
        continue;
      }
      PointT pt;
      pt.x = q.x(); pt.y = q.y(); pt.z = q.z();
      if (target_tree_->nearestKSearch(pt, 1, idx, d2) <= 0) {
        continue;
      }
      sum += std::min(static_cast<double>(d2[0]), cap2);
      ++n;
    }
    return n ? sum / static_cast<double>(n)
             : std::numeric_limits<double>::max();
  }

  // 按先验图包围盒(+边距)裁剪源点云:
  //   用猜测位姿把源点 (odom 系) 变换到 map 系, 落在包围盒内的点保留其
  //   odom 系原始坐标 (GICP 用的 guess 不变)。容差: xy / z 各自边距参数。
  //   fitness 是"全部源点均方最近邻距离"(PCL getFitnessScore 无截断), 图外
  //   点 (5~20 m) 平方后几十~几百 m^2, 会把均值拉爆并误杀正确解, 故先裁。
  CloudT::Ptr cropSourceToMapExtent(
    const CloudT::Ptr & src, const Eigen::Matrix4f & guess)
  {
    CloudT::Ptr out(new CloudT);
    if (!src) {
      return out;
    }
    Eigen::Vector3f lo, hi;
    {
      std::lock_guard<std::mutex> lock(map_mutex_);
      if (!map_bbox_valid_) {
        return src;   // 包围盒未就绪: 不裁剪
      }
      const float mxy = static_cast<float>(source_crop_xy_margin_);
      const float mz = static_cast<float>(source_crop_z_margin_);
      lo = map_min_ - Eigen::Vector3f(mxy, mxy, mz);
      hi = map_max_ + Eigen::Vector3f(mxy, mxy, mz);
    }
    // guess 只含 yaw + 平移 (见 makeTf), 直接展开旋转, 避免逐点构造矩阵
    const float c = guess(0, 0), s = guess(1, 0);
    const float tx = guess(0, 3), ty = guess(1, 3), tz = guess(2, 3);
    out->reserve(src->size());
    for (const auto & p : src->points) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
        continue;
      }
      const float mx = c * p.x - s * p.y + tx;
      const float my = s * p.x + c * p.y + ty;
      const float mz = p.z + tz;
      if (mx < lo.x() || mx > hi.x() || my < lo.y() || my > hi.y() ||
        mz < lo.z() || mz > hi.z())
      {
        continue;
      }
      out->push_back(p);
    }
    out->width = static_cast<uint32_t>(out->points.size());
    out->height = 1;
    return out;
  }

  static Eigen::Matrix4f makeTf(double x, double y, double z, double yaw)
  {
    Eigen::Matrix4f tf = Eigen::Matrix4f::Identity();
    const double c = std::cos(yaw), s = std::sin(yaw);
    tf(0, 0) = c; tf(0, 1) = -s; tf(0, 3) = x;
    tf(1, 0) = s; tf(1, 1) = c;  tf(1, 3) = y;
    tf(2, 3) = z;
    return tf;
  }

  static void decomposeTf(
    const Eigen::Matrix4f & tf, double & x, double & y, double & z,
    double & yaw)
  {
    x = tf(0, 3);
    y = tf(1, 3);
    z = tf(2, 3);
    yaw = std::atan2(tf(1, 0), tf(0, 0));
  }

  static double wrapAngle(double a)
  {
    while (a > M_PI) { a -= 2.0 * M_PI; }
    while (a < -M_PI) { a += 2.0 * M_PI; }
    return a;
  }

  // ---- 参数 / 配置 ----
  std::string cloud_topic_;
  std::string prior_map_path_;
  double map_poll_period_sec_{1.0};
  bool enabled_{false};
  double rate_hz_{0.5};
  double source_voxel_{0.2};
  double target_voxel_{0.2};
  int source_max_points_{8000};
  // 源点云按先验图范围预裁剪
  bool source_crop_enable_{true};
  double source_crop_xy_margin_{0.5};
  double source_crop_z_margin_{0.3};
  int source_crop_min_points_{200};
  // 选解评分先验罚项: 分数 += w_pos*|Δxy| + w_yaw*|Δyaw(deg)|
  double score_prior_pos_weight_{0.2};
  double score_prior_yaw_weight_{0.004};
  double gicp_max_corr_dist_{2.0};
  int gicp_max_iter_{50};
  double gicp_fitness_max_{1.0};
  double correction_max_delta_m_{1.0};
  double ema_alpha_{0.5};
  // 首次配准的初始位姿基座 (由 init_x/init_y/init_yaw 参数注入)
  double init_x_{0.0};
  double init_y_{0.0};
  double init_yaw_{0.0};
  // 初始化时是否先发布临时修正 (init_* 基座), 以及本张先验图是否已发过
  bool publish_init_guess_{true};
  bool init_guess_published_{false};
  std::string pose_correction_topic_;
  std::string fitness_topic_;
  std::string map_frame_;
  std::string odom_frame_;
  bool broadcast_tf_{true};

  // ---- 状态 ----
  std::mutex cloud_mutex_;
  CloudT::Ptr latest_cloud_;
  std::mutex map_mutex_;
  CloudT::Ptr target_cloud_;
  // 目标图 KD 树: 选解评分对全部源点求最近邻 (不受预裁剪影响)
  pcl::search::KdTree<PointT>::Ptr target_tree_;
  // 先验图包围盒 (map 系), 源点云预裁剪的范围来源
  Eigen::Vector3f map_min_{Eigen::Vector3f::Zero()};
  Eigen::Vector3f map_max_{Eigen::Vector3f::Zero()};
  bool map_bbox_valid_{false};
  bool map_ready_{false};
  bool need_init_{true};
  std::optional<std::filesystem::file_time_type> known_mtime_;
  std::atomic<bool> recreate_align_requested_{false};
  // 当前接受的 map->odom 修正 (T_map_odom)
  double corr_x_{0.0}, corr_y_{0.0}, corr_z_{0.0}, corr_yaw_{0.0};
  bool has_correction_{false};

  // ---- ROS 接口 ----
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr
    correction_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr fitness_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr map_poll_timer_;
  rclcpp::TimerBase::SharedPtr align_timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
    param_cb_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Relocalization3DNode>());
  rclcpp::shutdown();
  return 0;
}
