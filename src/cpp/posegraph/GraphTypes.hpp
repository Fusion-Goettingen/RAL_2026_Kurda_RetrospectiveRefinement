//Copyright (c) 2026 Aaron Kurda
//SPDX-License-Identifier: MIT
#pragma once
#include <Eigen/Core>
#include <unsupported/Eigen/SparseExtra>
#include <sophus/se3.hpp>

namespace graph {
    using SE3 = Sophus::SE3d;
    using Matrix6d = Eigen::Matrix<double,6,6>;
    using Vector6d = Eigen::Vector<double,6>;
    using std::vector;

    struct Node;
    struct Edge;
    struct PoseGraph;

    template<typename T, size_t nRows, size_t nCols>
    void sparse_block_triplets(const Eigen::Matrix<T,nRows,nCols>& A, std::vector<Eigen::Triplet<T>>& triplets, size_t startRow, size_t startCol)
    {
        for (size_t i = 0; i < nRows; ++i) {
            for (size_t j = 0; j < nCols; ++j) {
                if (A(i,j) != T(0)) {   // optional but recommended
                    triplets.emplace_back(startRow + i, startCol + j, A(i,j));
                }
            }
        }
    };

}  // namespace graph