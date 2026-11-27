/*
 * OpenVINS: An Open Platform for Visual-Inertial Research
 * Copyright (C) 2018-2023 Patrick Geneva
 * Copyright (C) 2018-2023 Guoquan Huang
 * Copyright (C) 2018-2023 OpenVINS Contributors
 * Copyright (C) 2018-2019 Kevin Eckenhoff
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

#ifndef OV_CORE_DEPTH_BUFFER_H
#define OV_CORE_DEPTH_BUFFER_H

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <mutex>
#include <utility>

#include <Eigen/Eigen>
#include <opencv2/opencv.hpp>

namespace ov_core {

/**
 * @brief Small time-indexed buffer of depth images.
 *
 * This is used by sensors that publish a metric depth stream (e.g. the Intel
 * RealSense D435) alongside the colour images. The depth images are expected
 * to be aligned to the colour frame, so that a pixel of the colour image can
 * be looked up directly in the depth image.
 *
 * The buffer keeps the images of the last couple of seconds, since the SLAM
 * landmarks are initialised with a delay (see dt_slam_delay) and therefore
 * refer to a depth image that is already in the past.
 *
 * This class is thread safe: the producer (a ROS subscriber) writes into it
 * while the estimator thread reads from it.
 */
class DepthBuffer {

public:
  /**
   * @brief Constructor
   * @param max_age Max age [s] of the images we keep around
   * @param max_size Max number of images we keep around
   */
  explicit DepthBuffer(double max_age = 2.0, size_t max_size = 60) {
    _max_age = max_age;
    _max_size = max_size;
  }

  /**
   * @brief Add a new depth image to the buffer.
   * @param timestamp Timestamp of the image [s]
   * @param depth Depth image (CV_16UC1 in mm or CV_32FC1 in meters)
   */
  void add(double timestamp, const cv::Mat &depth) {
    if (depth.empty())
      return;
    std::lock_guard<std::mutex> lock(_mutex);
    _buffer.emplace_back(timestamp, depth.clone());
    // Drop the images that are too old
    while (!_buffer.empty() && (timestamp - _buffer.front().first) > _max_age) {
      _buffer.pop_front();
    }
    // Drop the oldest images if we have too many
    while (_buffer.size() > _max_size) {
      _buffer.pop_front();
    }
  }

  /**
   * @brief Query the depth at a given pixel and time.
   *
   * The image which is closest in time to the requested timestamp is used.
   * If that image is further away than max_dt no depth is returned.
   *
   * @param timestamp Timestamp we want the depth for [s]
   * @param u Pixel column [px]
   * @param v Pixel row [px]
   * @param depth_m Resulting depth [m]
   * @param max_dt Max allowed time difference to the buffered image [s]
   * @param min_valid Min depth we consider valid [m]
   * @param max_valid Max depth we consider valid [m]
   * @return True if a valid depth was found
   */
  bool query(double timestamp, double u, double v, float &depth_m, double max_dt = 0.05, double min_valid = 0.2,
             double max_valid = 8.0) const {

    std::lock_guard<std::mutex> lock(_mutex);
    if (_buffer.empty())
      return false;

    // Find the image which is closest in time
    const std::pair<double, cv::Mat> *best = nullptr;
    double best_dt = std::numeric_limits<double>::max();
    for (const auto &img : _buffer) {
      double dt = std::abs(img.first - timestamp);
      if (dt < best_dt) {
        best_dt = dt;
        best = &img;
      }
    }
    if (best == nullptr || best_dt > max_dt)
      return false;

    // Get the pixel (with a half pixel offset so that we round correctly)
    int x = (int)std::round(u);
    int y = (int)std::round(v);
    if (x < 0 || y < 0 || x >= best->second.cols || y >= best->second.rows)
      return false;

    // Get the depth value
    float raw = 0.0f;
    if (best->second.type() == CV_16UC1) {
      raw = (float)best->second.at<uint16_t>(y, x) / 1000.0f; // mm -> m
    } else if (best->second.type() == CV_32FC1) {
      raw = best->second.at<float>(y, x); // already in meters
    } else {
      return false;
    }

    // Check that the depth is sane (the D435 reports 0 for invalid pixels)
    if (!std::isfinite(raw) || raw < min_valid || raw > max_valid)
      return false;

    depth_m = raw;
    return true;
  }

  /// Remove all the buffered images
  void clear() {
    std::lock_guard<std::mutex> lock(_mutex);
    _buffer.clear();
  }

  /// Number of images currently buffered
  size_t size() const {
    std::lock_guard<std::mutex> lock(_mutex);
    return _buffer.size();
  }

private:
  /// Mutex protecting the buffer
  mutable std::mutex _mutex;

  /// The buffered images (timestamp, image)
  std::deque<std::pair<double, cv::Mat>> _buffer;

  /// Max age of the buffered images [s]
  double _max_age;

  /// Max number of buffered images
  size_t _max_size;
};

} // namespace ov_core

#endif // OV_CORE_DEPTH_BUFFER_H
