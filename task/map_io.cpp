void mergeImportedMap(
    std::vector<uint8_t> & pixels, int width, int height)
  {
    std::lock_guard<std::mutex> lock(imported_map_mutex_);

    if (!imported_map_valid_ ||
      imported_map_width_ != width || imported_map_height_ != height ||
      imported_map_pixels_.size() != pixels.size())
    {
      return;
    }

    for (std::size_t index = 0; index < pixels.size(); ++index) {
      if (imported_map_pixels_[index] == 0 && pixels[index] == 205) {
        pixels[index] = 0;
      }
    }
    // 职责: 导入图占据格叠加到当前像素(仅覆盖未知格)
  }