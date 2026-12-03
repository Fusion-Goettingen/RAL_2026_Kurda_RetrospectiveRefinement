//Copyright (c) 2026 Aaron Kurda
//SPDX-License-Identifier: MIT
#pragma once
#include "GraphTypes.hpp"

namespace graph {
    struct Edge {
        int from_;
        int to_;
        SE3 constraint_;
        Matrix6d information_;
        Vector6d icp_correction_;
        float max_distance_;

        Edge(int from, int to, SE3 constraint, Matrix6d information, Vector6d icp_correction, double max_distance) {
            from_ = from;
            to_ = to;
            constraint_ = constraint;
            information_ = information;
            icp_correction_ = icp_correction;
            max_distance_ = max_distance;
        };
    };
} // namespace graph