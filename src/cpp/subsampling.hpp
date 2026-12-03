//Copyright (c) 2026 Aaron Kurda
//SPDX-License-Identifier: MIT
#pragma once
#include <vector>
#include <Eigen/Core>
#include "VoxelHashMap3T.hpp"

namespace subsampling {

    /// @brief Voxel subsample as in KISS-ICP. Inserts points into a voxel hash map and only returns the first inserted point per voxel.
    /// @tparam T dtype of points
    /// @tparam N dimensionality of points
    /// @param scan set of points \in R^N with dtype T, aka point cloud
    /// @param voxelsize size of voxels to subsample with
    /// @return M \subset `scan` 
    template <typename T>
    inline std::vector<Eigen::Matrix<T,3,1>> subsample_voxel(const vector<Eigen::Matrix<T,3,1>>& points, T voxelsize, size_t max_points_per_voxel) {
        VoxelHashMap3T<T> map(voxelsize,max_points_per_voxel);
        map.insertPoints(points);
        return map.points();
    };

} // namespace subsampling