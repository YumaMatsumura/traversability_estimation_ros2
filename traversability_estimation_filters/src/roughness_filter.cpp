/*
 * roughness_filter.cpp (ROS 2 port)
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

#include "traversability_estimation_filters/roughness_filter.hpp"

#include <grid_map_cv/utilities.hpp>
#include <grid_map_ros/grid_map_ros.hpp>

namespace filters
{

template<typename T>
RoughnessFilter<T>::RoughnessFilter()
: critical_value_(0.3),
  estimation_radius_(0.3),
  type_("traversability_roughness")
{
}

template<typename T>
RoughnessFilter<T>::~RoughnessFilter()
{
}

template<typename T>
bool RoughnessFilter<T>::configure()
{
  grid_map::ParameterReader param_reader(this->param_prefix_, this->params_interface_);
  if (!param_reader.get(std::string("critical_value"), critical_value_)) {
    RCLCPP_ERROR(
      this->logging_interface_->get_logger(),
      "RoughnessFilter did not find parameter 'critical_value'.");
    return false;
  }
  if (critical_value_ < 0.0) {
    RCLCPP_ERROR(
      this->logging_interface_->get_logger(), "Critical roughness must be greater than zero.");
    return false;
  }

  RCLCPP_DEBUG(this->logging_interface_->get_logger(), "Critical roughness = %f", critical_value_);

  if (!param_reader.get(std::string("estimation_radius"), estimation_radius_)) {
    RCLCPP_ERROR(
      this->logging_interface_->get_logger(),
      "RoughnessFilter did not find parameter 'estimation_radius'.");
    return false;
  }
  if (estimation_radius_ < 0.0) {
    RCLCPP_ERROR(
      this->logging_interface_->get_logger(),
      "Roughness estimation radius must be greater than zero.");
    return false;
  }

  RCLCPP_DEBUG(
    this->logging_interface_->get_logger(), "Roughness estimation radius = %f", estimation_radius_);

  if (!param_reader.get(std::string("map_type"), type_)) {
    RCLCPP_ERROR(
      this->logging_interface_->get_logger(), "RoughnessFilter did not find parameter 'map_type'.");
    return false;
  }

  RCLCPP_DEBUG(this->logging_interface_->get_logger(), "Roughness map type = %s", type_.c_str());

  return true;
}

template<typename T>
bool RoughnessFilter<T>::update(const T & mapIn, T & mapOut)
{
  mapOut = mapIn;
  mapOut.add(type_);

  double roughness_max = 0.0;
  for (grid_map::GridMapIterator it(mapOut); !it.isPastEnd(); ++it) {
    // Check if this is an empty cell (hole in the map).
    if (!mapOut.isValid(*it, "surface_normal_x")) {
      continue;
    }

    // Prepare data computation.
    const int max_number_of_cells =
      std::ceil(std::pow(2.0 * estimation_radius_ / mapOut.getResolution(), 2.0));
    Eigen::MatrixXd points(3, max_number_of_cells);

    // Requested position (center) of circle in map.
    grid_map::Position center;
    mapOut.getPosition(*it, center);

    // Gather surrounding data.
    std::size_t n_points = 0;
    for (grid_map::CircleIterator submap_it(mapOut, center, estimation_radius_);
      !submap_it.isPastEnd(); ++submap_it)
    {
      if (!mapOut.isValid(*submap_it, "elevation")) {
        continue;
      }

      Eigen::Vector3d point;
      mapOut.getPosition3("elevation", *submap_it, point);
      points.col(n_points) = point;
      n_points++;
    }

    const Eigen::Vector3d mean = points.leftCols(n_points).rowwise().sum() / n_points;

    // Compute standard deviation of submap.
    double normal_x = mapOut.at("surface_normal_x", *it);
    double normal_y = mapOut.at("surface_normal_y", *it);
    double normal_z = mapOut.at("surface_normal_z", *it);
    double plane_parameter = mean.x() * normal_x + mean.y() * normal_y + mean.z() * normal_z;
    double sum = 0.0;
    for (int i = 0; i < static_cast<int>(n_points); ++i) {
      double dist = normal_x * points(0, i) + normal_y * points(1, i) + normal_z * points(2, i) -
        plane_parameter;
      sum += std::pow(dist, 2.0);
    }
    double roughness = std::sqrt(sum / (n_points - 1));

    if (roughness < critical_value_) {
      mapOut.at(type_, *it) = 1.0 - roughness / critical_value_;
    } else {
      mapOut.at(type_, *it) = 0.0;
    }

    if (roughness > roughness_max) {
      roughness_max = roughness;
    }
  }

  RCLCPP_DEBUG(this->logging_interface_->get_logger(), "roughness max = %f", roughness_max);

  return true;
}

}  // namespace filters

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
  filters::RoughnessFilter<grid_map::GridMap>, filters::FilterBase<grid_map::GridMap>)
