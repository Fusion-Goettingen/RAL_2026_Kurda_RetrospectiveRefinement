//Copyright (c) 2026 Aaron Kurda
//SPDX-License-Identifier: MIT
#pragma once
#include <vector>
#include <queue>
#include <unsupported/Eigen/SparseExtra>
#include <algorithm>

#include "GraphTypes.hpp"
#include "Node.hpp"
#include "Edge.hpp"
#include "lie_algebra.hpp"
#include <cmath>


namespace graph
{
    struct PoseGraph{
        // Assumption: nodes_ are always sorted ascendingly
        vector<Node> nodes_;
        vector<Edge> edges_;

        PoseGraph() {};

        Node emplaceNode(const graph::SE3& pose) {
            int id = 1;
            if(!nodes_.empty()) {
                id = nodes_.back().id_ + 1;
            }
            auto& node = nodes_.emplace_back(id,pose);
            return node;
        };

        bool removeNodeById(int id) {
            Node dummy(id);
            auto it = std::lower_bound(nodes_.begin(), nodes_.end(), dummy);

            if (it != nodes_.end() && (*it).id_ == id) {
                nodes_.erase(it);
                return true;
            }
            return false;
        };

        void removeNodesUntilId(int id) {
            Node dummy(id + 1);
            auto it = std::lower_bound(nodes_.begin(), nodes_.end(), dummy, 
                [](const Node& a, const Node& b) {
                    return a.id_ < b.id_;
                });
            nodes_.erase(nodes_.begin(), it);
        }

        Edge emplaceEdge(int fromId, int toId, const graph::SE3& measurement, const Matrix6d& information, const graph::Vector6d& icp_correction, double max_distance) {
            auto& edge = edges_.emplace_back(fromId, toId, measurement, information, icp_correction, max_distance);
            return edge;
        };

        std::vector<Edge*> findEdgesFromToNodeById(int id) {
            std::vector<Edge*> edgesFromTo;
            edgesFromTo.reserve(50);
            auto it = edges_.begin();
            while(it != edges_.end()) {
                if((*it).from_ == id || (*it).to_ == id) {
                    edgesFromTo.push_back(&(*it));
                }
                ++it;
            }
            return edgesFromTo;
        };


        bool removeEdgesFromToNodeById(int id) {
            bool removed = false;
            auto it = edges_.begin();
            while(it != edges_.end()) {
                if((*it).from_ == id || (*it).to_ == id) {
                    it = edges_.erase(it);
                    removed = true;
                } else {
                    ++it;
                }
            }
            return removed;
        };

        bool removeEdgesUntilFromToNodeById(int id) {
            bool removed = false;
            auto it = edges_.begin();
            while(it != edges_.end()) {
                if((*it).from_ <= id || (*it).to_ <= id) {
                    it = edges_.erase(it);
                    removed = true;
                } else {
                    ++it;
                }
            }
            return removed;
        };

        void optimize(double gating_distance, double tau, double convergence_threshold, size_t max_iterations, bool only_last) {
            // create mapping between nodeId and index
            std::unordered_map<int, int> nodeIdToIndex;
            nodeIdToIndex.reserve(nodes_.size());
            for (int i = 0; i < nodes_.size(); ++i) {
                nodeIdToIndex[nodes_[i].id_] = i;
            }
            // and define function for querying the map, return -1 if the queried id is not part of the map
            auto queryNodeIdToIndex = [&](int nodeId) -> int {
                auto it = nodeIdToIndex.find(nodeId);
                if (it == nodeIdToIndex.end()) {
                    return -1;
                }
                return it->second;
            };

            auto computeOptimizationProblem = [&]() -> std::tuple<Eigen::SparseMatrix<double>,Eigen::SparseMatrix<double>> {
                std::vector<Eigen::Triplet<double>> H_triplets;
                std::vector<Eigen::Triplet<double>> r_triplets;
                
                // Construct optimization problem
                for(size_t i=0; i<edges_.size(); ++i) {
                    int indexI = queryNodeIdToIndex(edges_[i].from_);
                    int indexJ = queryNodeIdToIndex(edges_[i].to_);

                    auto from_inv_to = nodes_[indexI].pose_.inverse() * nodes_[indexJ].pose_;
                    const auto& constraint = edges_[i].constraint_;
                    const auto& information = edges_[i].information_;
                    const auto error = constraint.inverse() * from_inv_to;
                    
                    if(error.translation().norm() > gating_distance) {
                        continue;
                    }

                    auto _temp_w = tau + lie_algebra::plog(error).squaredNorm();
                    _temp_w = _temp_w * _temp_w;
                    auto w = (tau * tau) / _temp_w;
                    
                    const auto _temp = lie_algebra::jacob_dplogT_dT(error);
                    Eigen::Matrix<double,6,6> A = _temp * lie_algebra::jacob_dAB_dA(from_inv_to) * (-lie_algebra::jacob_dDexpe_de(constraint.inverse()));
                    Eigen::Matrix<double,6,6> B = _temp * lie_algebra::jacob_dDexpe_de(error);
                    const auto plog_error = lie_algebra::plog(error);
                    
                    Eigen::Matrix<double,6,6> ATOmega = A.transpose() * information * w;
                    Eigen::Matrix<double,6,6> BTOmega = B.transpose() * information * w;
                    
                    // Only i
                    Eigen::Matrix<double,6,6> ATOmegaA = ATOmega * A;
                    Eigen::Matrix<double,6,1> ATOmegae = ATOmega * plog_error;
                    sparse_block_triplets<double,6,6>(ATOmegaA,H_triplets,indexI*6,indexI*6);
                    sparse_block_triplets<double,6,1>(ATOmegae,r_triplets,indexI*6,0);
                    // Only j
                    Eigen::Matrix<double,6,6> BTOmegaB = BTOmega * B;
                    Eigen::Matrix<double,6,1> BTOmegae = BTOmega * plog_error;
                    sparse_block_triplets<double,6,6>(BTOmegaB,H_triplets,indexJ*6,indexJ*6);
                    sparse_block_triplets<double,6,1>(BTOmegae,r_triplets,indexJ*6,0);
                    // i and j
                    Eigen::Matrix<double,6,6> ATOmegaB = ATOmega * B;
                    Eigen::Matrix<double,6,6> BTOmegaA = BTOmega * A;
                    sparse_block_triplets<double,6,6>(ATOmegaB,H_triplets,indexI*6,indexJ*6);
                    sparse_block_triplets<double,6,6>(BTOmegaA,H_triplets,indexJ*6,indexI*6);
                    
                }

                const double fix_strength = 1e9;
                sparse_block_triplets<double,6,6>(1E1 * Eigen::Matrix<double,6,6>::Identity(),H_triplets,0,0);
                if(only_last) {
                    for (size_t i=0; i<nodes_.size()-1; i++) {
                        sparse_block_triplets<double,6,6>(fix_strength * Eigen::Matrix<double,6,6>::Identity(), H_triplets, i*6, i*6);
                    }
                }

                Eigen::SparseMatrix<double> H(nodes_.size()*6, nodes_.size()*6);
                Eigen::SparseMatrix<double> r(nodes_.size()*6, 1);

                H.setFromTriplets(H_triplets.begin(), H_triplets.end());
                r.setFromTriplets(r_triplets.begin(), r_triplets.end());

                return std::make_tuple(H,r);
            };


            bool converged = false;
            size_t i=0;
            while(i < max_iterations && !converged) {
                const auto &[H,b] = computeOptimizationProblem();

                Eigen::SimplicialCholesky<Eigen::SparseMatrix<double>> solver;
                solver.compute(H);
                if(solver.info() != Eigen::Success) {
                    std::cerr << "Pose Graph optimization failed" << std::endl;
                    return;
                }
                Eigen::SparseMatrix<double> sparse_delta_X = solver.solve(-b);
                Eigen::MatrixXd delta_X = sparse_delta_X.toDense();
                
                converged = true;
                for(size_t j=0; j<delta_X.rows()/6; j++) {
                    nodes_[j].pose_ = nodes_[j].pose_ * lie_algebra::pexp(delta_X.block<6,1>(j*6,0));
                    if(delta_X.block<6,1>(j*6,0).squaredNorm() > convergence_threshold) {
                        converged = false;
                    }
                }
                ++i;
            }
        };

        std::tuple<double, double, size_t> computeSigma(double max_lidar_distance, double min_motion_threshold) {
            // create mapping between nodeId and index
            std::unordered_map<int, int> nodeIdToIndex;
            nodeIdToIndex.reserve(nodes_.size());
            for (int i = 0; i < nodes_.size(); ++i) {
                nodeIdToIndex[nodes_[i].id_] = i;
            }
            // and define function for querying the map, return -1 if the queried id is not part of the map
            auto queryNodeIdToIndex = [&](int nodeId) -> int {
                auto it = nodeIdToIndex.find(nodeId);
                if (it == nodeIdToIndex.end()) {
                    return -1;
                }
                return it->second;
            };

            double mean_squarred_max_displacement = 0;
            double mean_squarred_translational_magnitude = 0;
            size_t num_samples = 0;
            //#pragma omp parallel for reduction(+:mean_squarred_max_displacement,mean_squarred_translational_magnitude)
            for(size_t i=0; i< edges_.size(); i++) {
                const Edge& e = edges_[i];
                //int indexI = queryNodeIdToIndex(edges_[i].from_);
                int indexJ = queryNodeIdToIndex(edges_[i].to_);
                auto motion_at_time_indexJ = nodes_[indexJ-1].pose_.inverse() * nodes_[indexJ].pose_; // Filtering out edges constructed from no motion
                if(motion_at_time_indexJ.translation().norm() < min_motion_threshold) {
                    continue;
                }
                num_samples++;
                double max_distance = e.max_distance_;
                if(max_lidar_distance > 0) {
                    max_distance = max_lidar_distance;
                }

                double theta = e.icp_correction_.tail(3).norm();
                double rot_dist = std::sin(0.5 * theta) * 2 * max_distance;
                double trans_dist = e.icp_correction_.head(3).norm();
                double total_dist = rot_dist + trans_dist;
                mean_squarred_max_displacement += (total_dist * total_dist);
                mean_squarred_translational_magnitude += e.constraint_.translation().squaredNorm(); 
            }
            mean_squarred_max_displacement = mean_squarred_max_displacement / num_samples;
            mean_squarred_translational_magnitude = mean_squarred_translational_magnitude / num_samples;
            return {mean_squarred_max_displacement, mean_squarred_translational_magnitude, num_samples};

        };

        void printNodes() {
            std::cout << "Nodes";
            for(const auto& node: nodes_) {
                std::cout << " " << node.id_;
            }
            std::cout << std::endl;
        }

        void printEdges() {
            std::cout << "Edges";
            for(const auto& edge: edges_) {
                std::cout << "(" << edge.from_<< "," << edge.to_ << "),";
            }
            std::cout << std::endl;
        }
    };
} // namespace graph
