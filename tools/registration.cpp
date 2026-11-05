#include "registration.hpp"

#include <cmath>
#include <cstddef>

namespace nav::tools
{

bool scorePose(
  const std::vector<Point> & samples,
  const std::vector<uint8_t> & score_mask,
  const Config & config,
  int width,
  int height,
  double x, double y, double yaw,
  double & out_score)
{
  if (config.resolution <= 0.0 || width <= 0 || height <= 0 ||
    score_mask.size() < static_cast<std::size_t>(width) * static_cast<std::size_t>(height))
  {
    return false;
  }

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

    if (ix < 0 || ix >= width || iy < 0 || iy >= height) {
      continue;
    }

    const std::size_t index =
      static_cast<std::size_t>(iy) *
      static_cast<std::size_t>(width) +
      static_cast<std::size_t>(ix);

    if (score_mask[index] != 0) {
      ++hits;
    }
  }

  if (considered < 40) {
    return false;
  }

  out_score = static_cast<double>(hits) / static_cast<double>(considered);
  return true;
}

}  // namespace nav::tools
