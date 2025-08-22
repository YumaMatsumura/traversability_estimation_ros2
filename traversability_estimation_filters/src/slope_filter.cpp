/*
 * slope_filter.cpp (ROS 2 port)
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

#include "traversability_estimation_filters/slope_filter.hpp"

#include <grid_map_cv/utilities.hpp>
#include <grid_map_ros/grid_map_ros.hpp>

namespace filters
{

template<typename T>
SlopeFilter<T>::SlopeFilter()
: critical_value_(M_PI_4),
  type_("traversability_roughness")
{
}

template<typename T>
SlopeFilter<T>::~SlopeFilter()
{
}

template<typename T>
bool SlopeFilter<T>::configure()
{
  grid_map::ParameterReader param_reader(this->param_prefix_, this->params_interface_);
  if (!param_reader.get(std::string("critical_value"), critical_value_)) {
    RCLCPP_ERROR(
      this->logging_interface_->get_logger(),
      "SlopeFilter did not find parameter 'critical_value'.");
    return false;
  }
  if (critical_value_ > M_PI_2 || critical_value_ < 0.0) {
    RCLCPP_ERROR(
      this->logging_interface_->get_logger(), "Critical slope must be in the interval [0, PI/2].");
    return false;
  }

  RCLCPP_DEBUG(this->logging_interface_->get_logger(), "Critical slope = %f", critical_value_);

  if (!param_reader.get(std::string("map_type"), type_)) {
    RCLCPP_ERROR(
      this->logging_interface_->get_logger(), "SlopeFilter did not find parameter 'map_type'.");
    return false;
  }

  RCLCPP_DEBUG(this->logging_interface_->get_logger(), "Slope map type = %s", type_.c_str());

  return true;
}

template<typename T>
bool SlopeFilter<T>::update(const T & mapIn, T & mapOut)
{
  // Add new layer to the elevation map.
  mapOut = mapIn;
  mapOut.add(type_);

  double slope, slope_max = 0.0;
  for (grid_map::GridMapIterator it(mapOut); !it.isPastEnd(); ++it) {
    // Check if there is a surface normal (empty cell).
    if (!mapOut.isValid(*it, "surface_normal_z")) {
      continue;
    }

    // Compute slope from surface normal z
    slope = std::acos(mapOut.at("surface_normal_z", *it));

    if (slope < critical_value_) {
      mapOut.at(type_, *it) = 1.0 - slope / critical_value_;
    } else {
      mapOut.at(type_, *it) = 0.0;
    }

    if (slope > slope_max) {
      slope_max = slope;
    }
  }

  RCLCPP_DEBUG(this->logging_interface_->get_logger(), "slope max = %f", slope_max);

  return true;
}

}  // namespace filters

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
  filters::SlopeFilter<grid_map::GridMap>, filters::FilterBase<grid_map::GridMap>)
