//Copyright (c) 2026 Aaron Kurda
//SPDX-License-Identifier: MIT
#pragma once
#include <Eigen/Core>
#include <sophus/se3.hpp>
#include <vector>
#include <tsl/robin_map.h>
#include <omp.h>
#include "util.hpp"

using std::vector;

template <typename T>
struct VoxelHashMap3T {
    using D = Eigen::Matrix<T,3,1>;
    using V = Eigen::Matrix<int,3,1>;

    struct VoxelHash {
        size_t operator()(const V &voxel) const {
            const uint32_t *vec = reinterpret_cast<const uint32_t *>(voxel.data());
            return (vec[0] * 73856093 ^ vec[1] * 19349669 ^ vec[2] * 83492791);
        }
    };

    T voxelsize;
    T inv_voxelsize;
    size_t N;
    T map_resolution;
    tsl::robin_map<V, std::vector<D>, VoxelHash> map;

    static constexpr int NEIGHBOR_OFFSETS[27][3] = {{-1, -1, -1}, {-1, -1, 0}, {-1, -1, 1}, {-1, 0, -1}, {-1, 0, 0}, {-1, 0, 1}, {-1, 1, -1}, {-1, 1, 0}, {-1, 1, 1},
                                                    {0, -1, -1}, {0, -1, 0}, {0, -1, 1}, {0, 0, -1}, {0, 0, 0}, {0, 0, 1}, {0, 1, -1}, {0, 1, 0}, {0, 1, 1},
                                                    {1, -1, -1}, {1, -1, 0}, {1, -1, 1}, {1, 0, -1}, {1, 0, 0}, {1, 0, 1}, {1, 1, -1}, {1, 1, 0}, {1, 1, 1}};
    


    inline V calculate_voxel(const D& point) const {
        return (point.array() * inv_voxelsize).floor().template cast<int>();
    };

    VoxelHashMap3T(T voxelsize, size_t N) {
        this->voxelsize = voxelsize;
        this->inv_voxelsize = 1 / voxelsize;
        this->N = N;
        this->map_resolution = std::sqrt(voxelsize * voxelsize / N);
    };

    void insertPoints(const vector<D>& points) {
        map.reserve(points.size() / 4);
        // Not parallelized
        for(size_t i=0; i<points.size(); i++) {
            V voxel = calculate_voxel(points[i]);
            // Taken from KISS-ICP
            auto search = map.find(voxel);
            if (search != map.end()) {
                auto &voxel_points = search.value();
                if (voxel_points.size() == N ||
                    std::any_of(voxel_points.cbegin(), voxel_points.cend(),
                                [&](const auto &voxel_point) {
                                    return (voxel_point - points[i]).norm() < map_resolution;
                                })) {
                    continue;
                }
                voxel_points.emplace_back(points[i]);
            } else {
                //std::vector<D> voxel_points;
                //voxel_points.reserve(N);
                //voxel_points.emplace_back(points[i]);
                //map.insert({voxel, std::move(voxel_points)});

                // This might be faster than the above solution
                map[voxel].emplace_back(points[i]);
            }
        }
    };

    void insertMap(const VoxelHashMap3T<T>& map) {
        vector<D> points = map.points();
        insertPoints(points);
    }

    void insertPointsAt(vector<D>& points, const Sophus::SE3d& pose) {
        util::transform_points(points,pose);
        insertPoints(points);
    };

    void insertMapAt(const VoxelHashMap3T<T>& map, const Sophus::SE3d& pose) {
        vector<D> points = map.points();
        insertPointsAt(points,pose);
    };


    void insertPointsRaw(const vector<D>& points) {
        map.reserve(points.size() / 4);
        // Not parallelized
        for(size_t i=0; i<points.size(); i++) {
            V voxel = calculate_voxel(points[i]);
            // Taken from KISS-ICP
            auto search = map.find(voxel);
            if (search != map.end()) {
                auto &voxel_points = search.value();
                if(voxel_points.size() == N) {
                    continue;
                }
                voxel_points.emplace_back(points[i]);
            } else {
                map[voxel].emplace_back(points[i]);
            }
        }
    };

    void insertMapRaw(const VoxelHashMap3T<T>& map) {
        vector<D> points = map.points();
        insertPointsRaw(points);
    }

    void insertPointsAtRaw(vector<D>& points, const Sophus::SE3d& pose) {
        util::transform_points(points,pose);
        insertPointsRaw(points);
    };

    void insertMapAtRaw(const VoxelHashMap3T<T>& map, const Sophus::SE3d& pose) {
        vector<D> points = map.points();
        insertPointsAtRaw(points,pose);
    };

    void pruneDistantVoxels(const Sophus::SE3d& pose, T max_dist)  {
        const Eigen::Matrix<T,3,1> center = pose.translation().template cast<T>();
        T max_squared_distance = max_dist * max_dist;
        V center_voxel = calculate_voxel(center);

        /*
        for (auto it = map.begin(); it != map.end();) {
            const auto &[voxel, voxel_points] = *it;
            T squared_distance = (center_voxel - voxel).squaredNorm();
            if(squared_distance > max_squared_distance) {
                it = map.erase(it);
            } else {
                ++it;
            }
        }*/
        // Might be faster than the above
        // Use a vector to store keys to erase
        std::vector<V> keys_to_erase;
        keys_to_erase.reserve(map.size());
        for (const auto& [voxel, voxel_points] : map) {
            T squared_distance = (center_voxel - voxel).squaredNorm();
            if (squared_distance > max_squared_distance) {
                keys_to_erase.push_back(voxel);
            }
        }
        // Erase all keys at once
        for (const auto& key : keys_to_erase) {
            map.erase(key);
        }
    };

    vector<D> points() const {
        vector<D> points;
        points.reserve(this->map.size() * N);
        for (const auto& [voxel, points_in_voxel] : this->map) {
            points.insert(points.end(), points_in_voxel.begin(), points_in_voxel.end());
        }
        return points;
    };

    std::tuple<vector<D>,vector<D>,vector<T>> query_correspondences(const vector<D>& query_points, T max_sqared_dist=std::numeric_limits<T>::max(), size_t threads=1) const {
        std::vector<std::vector<D>> local_source_per_thread(threads);
        std::vector<std::vector<D>> local_target_per_thread(threads);
        std::vector<std::vector<T>> local_squared_distances_per_thread(threads);

        #pragma omp parallel num_threads(threads)
        {
            int nthreads = omp_get_num_threads();
            int idx = omp_get_thread_num();
            std::vector<D>& local_source = local_source_per_thread[idx];
            std::vector<D>& local_target = local_target_per_thread[idx];
            std::vector<T>& local_squared_distances = local_squared_distances_per_thread[idx];
            local_source.reserve(query_points.size() / nthreads);
            local_target.reserve(query_points.size() / nthreads);
            local_squared_distances.reserve(query_points.size() / nthreads);
            
            #pragma omp for schedule(guided, 100)
            for(size_t i=0; i<query_points.size(); i++) {
                const D e = query_points[i];
                const V voxel = this->calculate_voxel(e);
                double min_squared_distance = max_sqared_dist;
                D min_element;
                
                for (const auto& o : NEIGHBOR_OFFSETS) {
                    V search_voxel = voxel + V(o[0], o[1], o[2]);
                    // TODO: maybe I have to remove the reference
                    const auto& search = this->map.find(search_voxel);
                    
                    if (search != this->map.end()) {
                        const std::vector<D>& search_voxel_elements = search.value();
                        for(const auto& p: search_voxel_elements) {
                            const T dx = e.x() - p.x();
                            const T dy = e.y() - p.y();
                            const T dz = e.z() - p.z();
                            const T squared_distance = dx*dx + dy*dy + dz*dz;
                            if(squared_distance < min_squared_distance) {
                                min_squared_distance = squared_distance;
                                min_element = p;
                            }
                        }
                    }
                }

                if(min_squared_distance < max_sqared_dist) {
                    local_source.push_back(e);
                    local_target.push_back(min_element);
                    local_squared_distances.push_back(min_squared_distance);
                }
            }
        }

        std::vector<D> source;
        std::vector<D> target;
        std::vector<T> squared_distances;

        size_t total = 0;
        for (auto& t : local_source_per_thread)
            total += t.size();

        source.reserve(total);
        target.reserve(total);
        squared_distances.reserve(total);

        for (size_t i = 0; i < local_source_per_thread.size(); ++i) {
            source.insert(source.end(),
                        local_source_per_thread[i].begin(),
                        local_source_per_thread[i].end());
            target.insert(target.end(),
                        local_target_per_thread[i].begin(),
                        local_target_per_thread[i].end());
            squared_distances.insert(squared_distances.end(),
                        local_squared_distances_per_thread[i].begin(),
                        local_squared_distances_per_thread[i].end());
        }
        return std::make_tuple(std::move(source),std::move(target),std::move(squared_distances));
    };
};

