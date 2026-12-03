//Copyright (c) 2026 Aaron Kurda
//SPDX-License-Identifier: MIT
#pragma once
#include <Eigen/Dense>
#include <sophus/se3.hpp>
#include <vector>
#include "GraphTypes.hpp"



namespace graph {

struct Node {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW 

    int id_;
    SE3 pose_;

    Node() {
        id_ = 0;
        pose_ = SE3();
    };

    Node(int id, const SE3& pose) {
        id_ = id;
        pose_ = pose;
    };

    int id() const { return id_; };
    const SE3& pose() const { return pose_; };


    // Used for std::lower_bound search in Graph.hpp
    Node(int id) {
        id_ = id;
    };

    bool operator<(const Node& other) const {
        return id_ < other.id_;
    };
};

}  // namespace graph