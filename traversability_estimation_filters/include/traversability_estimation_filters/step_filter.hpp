/*
 * step_filter.hpp (ROS 2 port)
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

#ifndef TRAVERSABILITY_ESTIMATION_FILTERS__STEP_FILTER_HPP_
#define TRAVERSABILITY_ESTIMATION_FILTERS__STEP_FILTER_HPP_

#include <string>

#include <filters/filter_base.hpp>

namespace filters
{

template<typename T>
class StepFilter : public filters::FilterBase<T>
{
public:
  StepFilter();
  virtual ~StepFilter();
  bool configure() override;
  bool update(const T & mapIn, T & mapOut) override;

private:
  double critical_value_;
  double first_window_radius_;
  double second_window_radius_;
  int n_cell_critical_;
  std::string type_;
};

}  // namespace filters

#endif  // TRAVERSABILITY_ESTIMATION_FILTERS__STEP_FILTER_HPP_
