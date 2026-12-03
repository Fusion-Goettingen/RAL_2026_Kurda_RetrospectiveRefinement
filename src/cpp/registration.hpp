//Copyright (c) 2026 Aaron Kurda
//SPDX-License-Identifier: MIT
#pragma once
#include <Eigen/Dense>
#include <vector>
#include <sophus/se3.hpp>
#include <sophus/so3.hpp>
#include <limits>
#include "VoxelHashMap3T.hpp"
#include "util.hpp"

namespace registration {
    using std::vector;
    using Sophus::SE3d;
    using Sophus::SO3d;

    using JTJ = Eigen::Matrix<double,6,6>;
    using JTr = Eigen::Matrix<double,6,1>;
    using JTJ_JTr = std::tuple<JTJ,JTr>;
    using ResultType = std::tuple<SE3d,JTJ,JTr,size_t,size_t>;

    JTJ_JTr align_point2point(
                vector<Eigen::Vector3f>& src, 
                vector<Eigen::Vector3f>& tgt, 
                vector<float>& weights,
                size_t threads=2
                ) {
        
        using D = Eigen::Matrix<float,3,1>;
        using J_r = std::tuple<Eigen::Matrix<float,3,6>,Eigen::Matrix<float,3,1>>;
        
        std::vector<Eigen::Matrix<float,6,6>> local_jtj_per_thread(threads, Eigen::Matrix<float,6,6>::Zero());
        std::vector<Eigen::Matrix<float,6,1>> local_jtr_per_thread(threads, Eigen::Matrix<float,6,1>::Zero());

        #pragma omp parallel num_threads(threads) 
        {
            int idx = omp_get_thread_num();
            Eigen::Matrix<float,6,6>& local_jtj = local_jtj_per_thread[idx];
            Eigen::Matrix<float,6,1>& local_jtr = local_jtr_per_thread[idx];

            #pragma omp for schedule(static)
            for(size_t i=0; i<src.size(); i++) {
                const float w = weights[i];

                Eigen::Matrix<float,3,1> p = src[i];
                Eigen::Matrix<float,3,1> r = p - tgt[i];

                Eigen::Matrix<float,3,3> px;
                px <<   0.0f,   -p.z(),  p.y(),
                        p.z(),  0.0f,  -p.x(),
                        -p.y(),  p.x(),  0.0f;

                local_jtj.block<3,3>(0,0).noalias() += w * Eigen::Matrix<float,3,3>::Identity();
                local_jtj.block<3,3>(0,3).noalias() += -w * px;
                local_jtj.block<3,3>(3,0).noalias() += -w * px.transpose();
                local_jtj.block<3,3>(3,3).noalias() += w * (px.transpose() * px);

                local_jtr.head<3>().noalias() += w * r;
                local_jtr.tail<3>().noalias() += -w * px.transpose() * r;
            }
        }
        
        // Dont know why but decided to already cast the matrices to double here
        Eigen::Matrix<float,6,6> jtj = Eigen::Matrix<float,6,6>::Zero();
        Eigen::Matrix<float,6,1> jtr = Eigen::Matrix<float,6,1>::Zero();
        for (size_t i = 0; i < local_jtj_per_thread.size(); ++i) {
            jtj.noalias() += local_jtj_per_thread[i];
            jtr.noalias() += local_jtr_per_thread[i];
        }

        return JTJ_JTr(std::move(jtj.template cast<double>()), std::move(jtr.template cast<double>()));
    };

    ResultType ICP(
                vector<Eigen::Vector3f> &frame,
                const VoxelHashMap3T<float>* map,
                double tau,
                double max_corrs_dist,
                size_t max_ICP_iters,
                double min_transf_magn,
                size_t min_num_correspondences,
                double alpha=1,
                double lambda=0,
                size_t threads=2
                ) {
        SE3d T_final;
        size_t num_correspondences = 1000000;
        size_t i = 0;
        double transformation_magnitude = std::numeric_limits<double>::max();
        double max_corrs_dist_squared = max_corrs_dist * max_corrs_dist;

        JTJ_JTr jtj_jtr;
        
        
        JTJ jtj;
        JTr jtr;
        
        Eigen::LDLT<Eigen::Matrix<double,6,6>> solver;
        while(i < max_ICP_iters && transformation_magnitude > min_transf_magn) {
            auto [src,tgt,dd] = map->query_correspondences(frame,max_corrs_dist_squared,threads);
            num_correspondences = src.size();
            if(num_correspondences < min_num_correspondences) {
                break;
            }
            util::calculate_weights(dd,tau,threads);
            jtj_jtr = align_point2point(src,tgt,dd,threads);
            jtj = std::get<0>(jtj_jtr);
            jtr = std::get<1>(jtj_jtr);
            jtj.noalias() += lambda * num_correspondences * Eigen::Matrix<double,6,6>::Identity();
            solver.compute(jtj);
            Eigen::Matrix<double,6,1> T_i_log = solver.solve(-jtr);
            SE3d T_i = lie_algebra::pexp(alpha * T_i_log);
            T_final = T_i * T_final;
            util::transform_points(frame,T_i,threads);
            ++i;

            if(T_i_log.norm() < min_transf_magn) {
                break;
            }
        }
        return ResultType(std::move(T_final),std::move(jtj),std::move(jtr),i,num_correspondences);
    };

    ResultType ICP_MC(
                vector<Eigen::Vector3f> &frame,
                const std::vector<VoxelHashMap3T<float>*>& maps,
                double tau,
                double max_corrs_dist,
                size_t max_ICP_iters,
                double min_transf_magn,
                size_t min_num_correspondences,
                double alpha=1,
                double lambda=0,
                size_t threads=2
                ) {

        SE3d T_final;
        size_t num_correspondences = 1000000;
        size_t i = 0;
        double transformation_magnitude = std::numeric_limits<double>::max();
        double max_corrs_dist_squared = max_corrs_dist * max_corrs_dist;

        JTJ_JTr jtj_jtr;
        
        
        JTJ jtj;
        JTr jtr;
        
        Eigen::LDLT<Eigen::Matrix<double,6,6>> solver;
        while(i < max_ICP_iters && transformation_magnitude > min_transf_magn) {
            std::vector<Eigen::Vector3f> src;
            std::vector<Eigen::Vector3f> tgt;
            std::vector<float> dd;
            for(auto map: maps) {
                auto [_src,_tgt,_dd] = map->query_correspondences(frame,max_corrs_dist_squared,threads);
                src.insert(src.end(),_src.begin(),_src.end());
                tgt.insert(tgt.end(),_tgt.begin(),_tgt.end());
                dd.insert(dd.end(),_dd.begin(),_dd.end());
            }
            num_correspondences = src.size();
            if(num_correspondences < min_num_correspondences) {
                break;
            }
            util::calculate_weights(dd,tau,threads);
            jtj_jtr = align_point2point(src,tgt,dd,threads);
            jtj = std::get<0>(jtj_jtr);
            jtr = std::get<1>(jtj_jtr);
            jtj.noalias() += lambda * num_correspondences * Eigen::Matrix<double,6,6>::Identity();
            solver.compute(jtj);
            Eigen::Matrix<double,6,1> T_i_log = solver.solve(-jtr);
            SE3d T_i = lie_algebra::pexp(alpha * T_i_log);
            T_final = T_i * T_final;
            util::transform_points(frame,T_i,threads);
            ++i;

            if(T_i_log.norm() < min_transf_magn) {
                break;
            }
        }
        return ResultType(std::move(T_final),std::move(jtj),std::move(jtr),i,num_correspondences);
    };

} // namespace registration