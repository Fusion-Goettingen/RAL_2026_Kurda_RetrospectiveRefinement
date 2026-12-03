//Copyright (c) 2026 Aaron Kurda
//SPDX-License-Identifier: MIT
#pragma once
#include <Eigen/Core>
#include <unsupported/Eigen/SparseExtra>
#include <sophus/se3.hpp>
#include <omp.h>
#include "posegraph/lie_algebra.hpp"

namespace util {

    template <typename T>
    void inline transform_points(std::vector<Eigen::Matrix<T,3,1>>& points, const Sophus::SE3d& transformation, size_t threads=1) {
        #pragma omp parallel for num_threads(threads) default(shared) schedule(guided, 100)
        for(size_t i=0; i<points.size(); i++) {
            Eigen::Vector3d _temp = points[i].template cast<double>();
            points[i] = (transformation * _temp).template cast<T>();
        }
    };

    inline void calculate_weights(std::vector<float>& squared_distances, float tau, size_t threads=1) {
        float tau_squared = tau * tau;

        #pragma omp parallel for num_threads(threads) default(shared) schedule(guided, 100)
        for(size_t i=0; i < squared_distances.size(); i++) {
            float _temp = tau + squared_distances[i];
            _temp = _temp * _temp;
            squared_distances[i] = tau_squared / _temp;
        }
    };

    template <typename T>
    void inline deskew(std::vector<Eigen::Matrix<T,3,1>>& points, const std::vector<double>& timestamps, const Sophus::SE3d& delta_T, size_t threads=1) {
        //Assumes that timpstamps are normaized between 0 and 1
        Eigen::Matrix<double,6,1> delta_T_log = lie_algebra::plog(delta_T);
        #pragma omp parallel for num_threads(threads) default(shared) schedule(guided, 100)
        for(size_t i=0; i<points.size(); ++i) {
            auto T_i = lie_algebra::pexp(delta_T_log * (timestamps[i] - 0.5));
            Eigen::Vector3d _temp = points[i].template cast<double>();
            points[i] = (T_i * _temp).template cast<T>();
        }
    };

} // namespace util