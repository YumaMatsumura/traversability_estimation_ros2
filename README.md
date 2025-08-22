# traversability_estimation_ros2

This package is a **ROS 2 port** of the original
[traversability_estimation](https://github.com/leggedrobotics/traversability_estimation.git)
developed at the Autonomous Systems Lab, ETH Zurich.

## Acknowledgement

Original authors:
- Martin Wermelinger (ETH Zurich, Autonomous Systems Lab)  
- Peter Fankhauser (ETH Zurich, Autonomous Systems Lab)  

ROS 2 port and current maintainer:
- Yuma Matsumura (2025)

### Traversability Estimation Filters

The traversability estimation filters can be applied to an elevation map. Each filter adds an additional layer to the elevation map and computes a value for every cell of the map.

* *[Slope Filter:](traversability_estimation_filters/src/slope_filter.cpp)* Computes the slope traversability value based on an elevation map.

* *[Roughness Filter:](traversability_estimation_filters/src/roughness_filter.cpp)* Computes the roughness traversability value based on an elevation map.

* *[Step Filter:](traversability_estimation_filters/src/step_filter.cpp)* Compute the step traversability value based on an elevation map.

## License

This package is distributed under the **BSD-3-Clause License**.

Copyright (c) 2015, Peter Fankhauser  
Copyright (c) 2025, Yuma Matsumura  

See the [LICENSE](./LICENSE) file for details.
