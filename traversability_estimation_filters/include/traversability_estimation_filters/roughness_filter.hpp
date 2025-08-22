/*
 * roughness_filter.hpp (ROS 2 port)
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

#ifndef TRAVERSABILITY_ESTIMATION_FILTERS__ROUGHNESS_FILTER_HPP_
#define TRAVERSABILITY_ESTIMATION_FILTERS__ROUGHNESS_FILTER_HPP_

#include <string>

#include <filters/filter_base.hpp>

namespace filters
{

template<typename T>
class RoughnessFilter : public filters::FilterBase<T>
{
public:
  RoughnessFilter();
  virtual ~RoughnessFilter();
  bool configure() override;
  bool update(const T & mapIn, T & mapOut) override;

private:
  double critical_value_;
  double estimation_radius_;
  std::string type_;
};

}  // namespace filters

#endif  // TRAVERSABILITY_ESTIMATION__ROUGHNESS_FILTER_HPP_
