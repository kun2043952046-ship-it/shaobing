#include "file_yaml.hpp"

#include <fstream>

#include "rclcpp/logging.hpp"

namespace nav::io
{

bool writeMapYaml(
  const std::string & path,
  const nav::tools::Config & config,
  const std::string & image_name,
  int width,
  int height,
  rclcpp::Logger logger)
{
  std::ofstream file(path, std::ios::trunc);

  if (!file) {
    RCLCPP_ERROR(logger, "无法创建地图 YAML: %s", path.c_str());
    return false;
  }

  // PGM 第 0 行在图像顶部 = ymax 侧, 因此 origin 的 y 取 ymin (map_server
  //   的 origin 是图像左下角像素在世界系的坐标)。
  file << "image: " << image_name << "\n";
  file << "resolution: " << config.resolution << "\n";
  file << "origin: [" << config.xmin << ", " << config.ymin << ", 0.0]\n";
  file << "negate: 0\n";
  file << "occupied_thresh: 0.1\n";
  file << "free_thresh: 0.9\n";
  // 附注字段 (不影响 map_server, 供本节点导入时校验尺寸/一致性)
  file << "# width: " << width << "\n";
  file << "# height: " << height << "\n";
  file << "# xmin: " << config.xmin << "\n";
  file << "# ymin: " << config.ymin << "\n";
  file << "# xmax: " << config.xmax << "\n";
  file << "# ymax: " << config.ymax << "\n";

  if (!file.good()) {
    RCLCPP_ERROR(logger, "写入地图 YAML 失败: %s", path.c_str());
    return false;
  }

  return true;
}

}  // namespace nav::io
