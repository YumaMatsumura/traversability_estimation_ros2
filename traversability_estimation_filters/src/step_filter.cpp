/*
 * step_filter.cpp (ROS 2 port)
 *
 * Original version:
 *   Author: Martin Wermelinger
 *   Institute: ETH Zurich, Autonomous Systems Lab
 *   Copyright (c) 2015, Peter Fankhauser
 *   License: BSD-3-Clause
 *
 * This file has been modified for ROS 2 by:
 *   Author: Yuma Matsumura
 *   Copyright (c) 2025, Yuma Matsumura
 *   License: BSD-3-Clause
 */

#include "traversability_estimation_filters/step_filter.hpp"

#include <grid_map_cv/utilities.hpp>
#include <grid_map_ros/grid_map_ros.hpp>

namespace filters
{

template<typename T>
StepFilter<T>::StepFilter()
: critical_value_(0.3),
  first_window_radius_(0.08),
  second_window_radius_(0.08),
  n_cell_critical_(5),
  type_("traversability_step")
{
}

template<typename T>
StepFilter<T>::~StepFilter()
{
}

template<typename T>
bool StepFilter<T>::configure()
{
  grid_map::ParameterReader param_reader(this->param_prefix_, this->params_interface_);
  if (!param_reader.get(std::string("critical_value"), critical_value_)) {
    RCLCPP_ERROR(
      this->logging_interface_->get_logger(),
      "StepFilter did not find parameter 'critical_value'.");
    return false;
  }
  if (critical_value_ < 0.0) {
    RCLCPP_ERROR(
      this->logging_interface_->get_logger(), "Critical step height must be greater than zero.");
    return false;
  }

  RCLCPP_DEBUG(
    this->logging_interface_->get_logger(), "Critical step height = %f", critical_value_);

  if (!param_reader.get(std::string("first_window_radius"), first_window_radius_)) {
    RCLCPP_ERROR(
      this->logging_interface_->get_logger(),
      "StepFilter did not find parameter 'first_window_radius'.");
    return false;
  }
  if (first_window_radius_ < 0.0) {
    RCLCPP_ERROR(
      this->logging_interface_->get_logger(), "First window radius must be greater than zero.");
    return false;
  }

  RCLCPP_DEBUG(
    this->logging_interface_->get_logger(), "First window radius of step filter = %f",
    first_window_radius_);

  if (!param_reader.get(std::string("second_window_radius"), second_window_radius_)) {
    RCLCPP_ERROR(
      this->logging_interface_->get_logger(),
      "StepFilter did not find parameter 'second_window_radius'.");
    return false;
  }
  if (second_window_radius_ < 0.0) {
    RCLCPP_ERROR(
      this->logging_interface_->get_logger(), "Second window radius must be greater than zero.");
    return false;
  }

  RCLCPP_DEBUG(
    this->logging_interface_->get_logger(), "Second window radius of step filter = %f",
    second_window_radius_);

  if (!param_reader.get(std::string("critical_cell_number"), n_cell_critical_)) {
    RCLCPP_ERROR(
      this->logging_interface_->get_logger(),
      "StepFilter did not find parameter 'critical_cell_number'.");
    return false;
  }
  if (n_cell_critical_ <= 0) {
    RCLCPP_ERROR(
      this->logging_interface_->get_logger(), "Critical cell number must be greater than zero.");
    return false;
  }

  RCLCPP_DEBUG(
    this->logging_interface_->get_logger(), "Number of critical cells of step filter = %d",
    n_cell_critical_);

  if (!param_reader.get(std::string("map_type"), type_)) {
    RCLCPP_ERROR(
      this->logging_interface_->get_logger(), "StepFilter did not find parameter 'map_type'.");
    return false;
  }

  RCLCPP_DEBUG(this->logging_interface_->get_logger(), "Step map type = %s", type_.c_str());

  return true;
}

template<typename T>
bool StepFilter<T>::update(const T & mapIn, T & mapOut)
{
  // Add new layer to the elevation map.
  mapOut = mapIn;
  mapOut.add(type_);
  mapOut.add("step_height");

  double height, step;

  // First iteration through the elevation map.
  for (grid_map::GridMapIterator it(mapOut); !it.isPastEnd(); ++it) {
    if (!mapOut.isValid(*it, "elevation")) {
      continue;
    }

    height = mapOut.at("elevation", *it);
    double height_max, height_min;

    // Requested position (center) of circle in map.
    Eigen::Vector2d center;
    mapOut.getPosition(*it, center);

    // Get the highest step in the circular window.
    bool init = false;
    for (grid_map::CircleIterator submap_it(mapOut, center, first_window_radius_);
      !submap_it.isPastEnd(); ++submap_it)
    {
      if (!mapOut.isValid(*submap_it, "elevation")) {
        continue;
      }
      height = mapOut.at("elevation", *submap_it);
      // Init height_max and height_min
      if (!init) {
        height_max = height;
        height_min = height;
        init = true;
        continue;
      }
      if (height > height_max) {
        height_max = height;
      }
      if (height < height_min) {
        height_min = height;
      }
    }

    if (init) {
      mapOut.at("step_height", *it) = height_max - height_min;
    }
  }

  // Second iteration through the elevation map.
  for (grid_map::GridMapIterator it(mapOut); !it.isPastEnd(); ++it) {
    int n_cells = 0;
    double step_max = 0.0;
    bool is_valid = false;

    // Requested position (center) of circle in map.
    Eigen::Vector2d center;
    mapOut.getPosition(*it, center);

    // Compute the step height.
    for (grid_map::CircleIterator submap_it(mapOut, center, second_window_radius_);
      !submap_it.isPastEnd(); ++submap_it)
    {
      if (!mapOut.isValid(*submap_it, "step_height")) {
        continue;
      }
      is_valid = true;
      if (mapOut.at("step_height", *submap_it) > step_max) {
        step_max = mapOut.at("step_height", *submap_it);
      }
      if (mapOut.at("step_height", *submap_it) > critical_value_) {
        n_cells++;
      }
    }

    if (is_valid) {
      step = std::min(
        step_max, static_cast<double>(n_cells) / static_cast<double>(n_cell_critical_) * step_max);
      if (step < critical_value_) {
        mapOut.at(type_, *it) = 1.0 - step / critical_value_;
      } else {
        mapOut.at(type_, *it) = 0.0;
      }
    }
  }
  // Remove unnecessary layer
  mapOut.erase("step_height");

  return true;
}

}  // namespace filters

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
  filters::StepFilter<grid_map::GridMap>, filters::FilterBase<grid_map::GridMap>)
