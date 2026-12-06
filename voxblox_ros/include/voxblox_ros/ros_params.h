#ifndef VOXBLOX_ROS_ROS_PARAMS_H_
#define VOXBLOX_ROS_ROS_PARAMS_H_

#include <voxblox_ros/ros_interface.hpp>

#include <voxblox/alignment/icp.h>
#include <voxblox/core/esdf_map.h>
#include <voxblox/core/tsdf_map.h>
#include <voxblox/integrator/esdf_integrator.h>
#include <voxblox/integrator/tsdf_integrator.h>
#include <voxblox/mesh/mesh_integrator.h>

namespace voxblox {
template <typename T>
inline T declareOrGetParam(const NodeHandle& nh, const std::string& name, const T& default_value) {
  if (nh->has_parameter(name)) {
    T val = default_value;
    try {
      nh->get_parameter(name, val);
    } catch (...) {
      // Type mismatch (e.g. int vs double in YAML); fall back to double/int conversion
      auto p = nh->get_parameter(name);
      if constexpr (std::is_floating_point_v<T>) {
        if (p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
          return static_cast<T>(p.as_int());
        } else if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
          return static_cast<T>(p.as_double());
        }
      } else if constexpr (std::is_integral_v<T> && !std::is_same_v<T, bool>) {
        if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
          return static_cast<T>(p.as_double());
        } else if (p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
          return static_cast<T>(p.as_int());
        }
      }
    }
    return val;
  }
  return nh->declare_parameter<T>(name, default_value);
}

inline std::string declareOrGetParam(const NodeHandle& nh, const std::string& name, const char* default_value) {
  return declareOrGetParam<std::string>(nh, name, std::string(default_value));
}


// inline TsdfMap::Config getTsdfMapConfigFromRosParam(
//     const NodeHandle& nh_private) {
//   TsdfMap::Config tsdf_config;

//   /**
//    * Workaround for OS X on mac mini not having specializations for float
//    * for some reason.
//    */
//   double voxel_size = tsdf_config.tsdf_voxel_size;
//   int voxels_per_side = tsdf_config.tsdf_voxels_per_side;
//   voxel_size = declareOrGetParam(nh_private, "tsdf_voxel_size", voxel_size);
//   voxels_per_side = declareOrGetParam(nh_private, "tsdf_voxels_per_side", voxels_per_side);
  
//   if (!isPowerOfTwo(voxels_per_side)) {
//     RCLCPP_ERROR(nh_private->get_logger(), 
//                  "voxels_per_side must be a power of 2, setting to default value");
//     voxels_per_side = tsdf_config.tsdf_voxels_per_side;
//   }

//   tsdf_config.tsdf_voxel_size = static_cast<FloatingPoint>(voxel_size);
//   tsdf_config.tsdf_voxels_per_side = voxels_per_side;

//   return tsdf_config;
// }
inline TsdfMap::Config getTsdfMapConfigFromRosParam(
    const NodeHandle& nh_private) {
  TsdfMap::Config tsdf_config;

  /**
   * Workaround for OS X on mac mini not having specializations for float
   * for some reason.
   */
  double voxel_size = tsdf_config.tsdf_voxel_size;
  int voxels_per_side = tsdf_config.tsdf_voxels_per_side;
  
  // Try to declare parameter, but if already declared, just get it
  try {
    voxel_size = declareOrGetParam(nh_private, "tsdf_voxel_size", voxel_size);
  } catch (const rclcpp::exceptions::ParameterAlreadyDeclaredException&) {
    voxel_size = nh_private->get_parameter("tsdf_voxel_size").as_double();
  }
  
  try {
    voxels_per_side = declareOrGetParam(nh_private, "tsdf_voxels_per_side", voxels_per_side);
  } catch (const rclcpp::exceptions::ParameterAlreadyDeclaredException&) {
    voxels_per_side = nh_private->get_parameter("tsdf_voxels_per_side").as_int();
  }
  
  if (!isPowerOfTwo(voxels_per_side)) {
    RCLCPP_ERROR(nh_private->get_logger(), 
                 "voxels_per_side must be a power of 2, setting to default value");
    voxels_per_side = tsdf_config.tsdf_voxels_per_side;
  }

  tsdf_config.tsdf_voxel_size = static_cast<FloatingPoint>(voxel_size);
  tsdf_config.tsdf_voxels_per_side = voxels_per_side;

  return tsdf_config;
}

inline ICP::Config getICPConfigFromRosParam(const NodeHandle& nh_private) {
  ICP::Config icp_config;

  icp_config.min_match_ratio = declareOrGetParam(nh_private, 
      "icp_min_match_ratio", icp_config.min_match_ratio);
  icp_config.subsample_keep_ratio = declareOrGetParam(nh_private, 
      "icp_subsample_keep_ratio", icp_config.subsample_keep_ratio);
  icp_config.mini_batch_size = declareOrGetParam(nh_private, 
      "icp_mini_batch_size", icp_config.mini_batch_size);
  icp_config.refine_roll_pitch = declareOrGetParam(nh_private, 
      "icp_refine_roll_pitch", icp_config.refine_roll_pitch);
  icp_config.inital_translation_weighting = declareOrGetParam(nh_private, 
      "icp_inital_translation_weighting", icp_config.inital_translation_weighting);
  icp_config.inital_rotation_weighting = declareOrGetParam(nh_private, 
      "icp_inital_rotation_weighting", icp_config.inital_rotation_weighting);

  return icp_config;
}

inline TsdfIntegratorBase::Config getTsdfIntegratorConfigFromRosParam(
    const NodeHandle& nh_private) {
  TsdfIntegratorBase::Config integrator_config;

  integrator_config.voxel_carving_enabled = true;

  const TsdfMap::Config tsdf_config = getTsdfMapConfigFromRosParam(nh_private);
  integrator_config.default_truncation_distance =
      tsdf_config.tsdf_voxel_size * 4;

  double truncation_distance = integrator_config.default_truncation_distance;
  double max_weight = integrator_config.max_weight;
  
  integrator_config.voxel_carving_enabled = declareOrGetParam(nh_private, 
      "voxel_carving_enabled", integrator_config.voxel_carving_enabled);
  truncation_distance = declareOrGetParam(nh_private, 
      "truncation_distance", truncation_distance);
  integrator_config.max_ray_length_m = declareOrGetParam(nh_private, 
      "max_ray_length_m", integrator_config.max_ray_length_m);
  integrator_config.min_ray_length_m = declareOrGetParam(nh_private, 
      "min_ray_length_m", integrator_config.min_ray_length_m);
  max_weight = declareOrGetParam(nh_private, "max_weight", max_weight);

  integrator_config.use_const_weight = declareOrGetParam(nh_private, 
      "use_const_weight", integrator_config.use_const_weight);
  integrator_config.use_symmetric_weight_dropoff = declareOrGetParam(nh_private, 
      "use_symmetric_weight_dropoff", integrator_config.use_symmetric_weight_dropoff);
  integrator_config.use_weight_dropoff = declareOrGetParam(nh_private, 
      "use_weight_dropoff", integrator_config.use_weight_dropoff);

  integrator_config.allow_clear = declareOrGetParam(nh_private, 
      "allow_clear", integrator_config.allow_clear);
  integrator_config.start_voxel_subsampling_factor = declareOrGetParam(nh_private, 
      "start_voxel_subsampling_factor", integrator_config.start_voxel_subsampling_factor);
  integrator_config.max_consecutive_ray_collisions = declareOrGetParam(nh_private, 
      "max_consecutive_ray_collisions", integrator_config.max_consecutive_ray_collisions);
  integrator_config.clear_checks_every_n_frames = declareOrGetParam(nh_private, 
      "clear_checks_every_n_frames", integrator_config.clear_checks_every_n_frames);
  integrator_config.max_integration_time_s = declareOrGetParam(nh_private, 
      "max_integration_time_s", integrator_config.max_integration_time_s);
  integrator_config.enable_anti_grazing = declareOrGetParam(nh_private, 
      "anti_grazing", integrator_config.enable_anti_grazing);
  integrator_config.clearing_ray_weight_factor = declareOrGetParam(nh_private, 
      "clearing_ray_weight_factor", integrator_config.clearing_ray_weight_factor);
  integrator_config.weight_ray_by_range = declareOrGetParam(nh_private, 
      "weight_ray_by_range", integrator_config.weight_ray_by_range);
  integrator_config.integration_order_mode = declareOrGetParam(nh_private, 
      "integration_order_mode", integrator_config.integration_order_mode);

  integrator_config.default_truncation_distance =
      static_cast<float>(truncation_distance);
  integrator_config.max_weight = static_cast<float>(max_weight);

  return integrator_config;
}

inline EsdfMap::Config getEsdfMapConfigFromRosParam(
    const NodeHandle& nh_private) {
  EsdfMap::Config esdf_config;

  const TsdfMap::Config tsdf_config = getTsdfMapConfigFromRosParam(nh_private);
  esdf_config.esdf_voxel_size = tsdf_config.tsdf_voxel_size;
  esdf_config.esdf_voxels_per_side = tsdf_config.tsdf_voxels_per_side;

  return esdf_config;
}

inline EsdfIntegrator::Config getEsdfIntegratorConfigFromRosParam(
    const NodeHandle& nh_private) {
  EsdfIntegrator::Config esdf_integrator_config;

  TsdfIntegratorBase::Config tsdf_integrator_config =
      getTsdfIntegratorConfigFromRosParam(nh_private);

  esdf_integrator_config.min_distance_m =
      tsdf_integrator_config.default_truncation_distance / 2.0;

  esdf_integrator_config.full_euclidean_distance = declareOrGetParam(nh_private, 
      "esdf_euclidean_distance", esdf_integrator_config.full_euclidean_distance);
  esdf_integrator_config.max_distance_m = declareOrGetParam(nh_private, 
      "esdf_max_distance_m", esdf_integrator_config.max_distance_m);
  esdf_integrator_config.min_distance_m = declareOrGetParam(nh_private, 
      "esdf_min_distance_m", esdf_integrator_config.min_distance_m);
  esdf_integrator_config.default_distance_m = declareOrGetParam(nh_private, 
      "esdf_default_distance_m", esdf_integrator_config.default_distance_m);
  esdf_integrator_config.min_diff_m = declareOrGetParam(nh_private, 
      "esdf_min_diff_m", esdf_integrator_config.min_diff_m);
  esdf_integrator_config.clear_sphere_radius = declareOrGetParam(nh_private, 
      "clear_sphere_radius", esdf_integrator_config.clear_sphere_radius);
  esdf_integrator_config.occupied_sphere_radius = declareOrGetParam(nh_private, 
      "occupied_sphere_radius", esdf_integrator_config.occupied_sphere_radius);
  esdf_integrator_config.add_occupied_crust = declareOrGetParam(nh_private, 
      "esdf_add_occupied_crust", esdf_integrator_config.add_occupied_crust);
  
  if (esdf_integrator_config.default_distance_m <
      esdf_integrator_config.max_distance_m) {
    esdf_integrator_config.default_distance_m =
        esdf_integrator_config.max_distance_m;
  }

  return esdf_integrator_config;
}

inline MeshIntegratorConfig getMeshIntegratorConfigFromRosParam(
    const NodeHandle& nh_private) {
  MeshIntegratorConfig mesh_integrator_config;

  mesh_integrator_config.min_weight = declareOrGetParam(nh_private, 
      "mesh_min_weight", mesh_integrator_config.min_weight);
  mesh_integrator_config.use_color = declareOrGetParam(nh_private, 
      "mesh_use_color", mesh_integrator_config.use_color);

  return mesh_integrator_config;
}

}  // namespace voxblox

#endif  // VOXBLOX_ROS_ROS_PARAMS_H_