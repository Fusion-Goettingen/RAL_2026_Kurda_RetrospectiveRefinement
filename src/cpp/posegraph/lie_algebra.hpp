//Copyright (c) 2026 Aaron Kurda
//SPDX-License-Identifier: MIT
#pragma once
#include <Eigen/Core>
#include <sophus/se3.hpp>
#include <unsupported/Eigen/KroneckerProduct>

namespace lie_algebra {

inline Eigen::Matrix<double,6,1> plog(const Sophus::SE3d& T) {
    Eigen::Matrix<double,6,1> res2 = Eigen::Matrix<double,6,1>::Zero();
    res2.block<3,1>(0,0) = T.translation();
    res2.block<3,1>(3,0) = T.so3().log();
    return res2;
};

inline Sophus::SE3d pexp(const Eigen::Matrix<double,6,1>& epsilon) {
    Sophus::SE3d T(Sophus::SO3d::exp(epsilon.tail(3)),epsilon.head(3));
    return T;
};

// Following the notation of https://arxiv.org/pdf/2103.15980#equation.10.3.35
// Eq: 10.11
inline Eigen::Matrix<double,3,9> jacob_dlogR_dR(const Sophus::SO3d& R) {
    Eigen::Matrix<double,3,9> res = Eigen::Matrix<double,3,9>::Zero();
    Eigen::Matrix3d R_mat = R.matrix();
    double cos_theta = (R_mat.trace() - 1.0) / 2.0;
    double theta = acos(cos_theta);
    double sin_theta = sqrt(1.0 - cos_theta * cos_theta);
    if(cos_theta > 0.999) {
        double b = 0.5;
        res(1,2) = -b;
        res(2,1) = b;
        res(0,5) = b;
        res(2,3) = -b;
        res(0,7) = -b;
        res(1,6) = b;
    } else {
        Eigen::Vector3d a = Eigen::Vector3d(R_mat(2,1) - R_mat(1,2),
                                            R_mat(0,2) - R_mat(2,0),
                                            R_mat(1,0) - R_mat(0,1)) * ((theta * cos_theta - sin_theta) / (4 * (sin_theta * sin_theta * sin_theta)));
        double b = theta / (2 * sin_theta);

        res.block<3,1>(0,0) = a;
        res(1,2) = -b;
        res(2,1) = b;
        res.block<3,1>(0,4) = a;
        res(0,5) = b;
        res(2,3) = -b;
        res.block<3,1>(0,8) = a;
        res(0,7) = -b;
        res(1,6) = b;
    }
    return res;
};

// Eq: 10.35
inline Eigen::Matrix<double,6,12> jacob_dplogT_dT(const Sophus::SE3d& D) {
    Eigen::Matrix<double,6,12> res = Eigen::Matrix<double,6,12>::Zero();
    res.block<3,3>(0,9) = Eigen::Matrix3d::Identity();
    res.block<3,9>(3,0) = jacob_dlogR_dR(D.so3());
    return res;
};

// Eq: 7.13
inline Eigen::Matrix<double,12,12> jacob_dAB_dA(const Sophus::SE3d& B) {
    Eigen::Matrix<double,12,12> res = Eigen::Matrix<double,12,12>::Zero();
    Eigen::Matrix<double,4,4> B_mat_T = B.matrix().transpose();
    Eigen::kroneckerProduct(B_mat_T,Eigen::Matrix3d::Identity()).evalTo(res);
    return res;
};

// Eq: 10.19
inline Eigen::Matrix<double,12,6> jacob_dDexpe_de(const Sophus::SE3d& D) {
    Eigen::Matrix<double,12,6> res = Eigen::Matrix<double,12,6>::Zero();
    Eigen::Matrix3d R = D.rotationMatrix();
    Eigen::Vector3d dc1 = R.block<3,1>(0,0);
    Eigen::Vector3d dc2 = R.block<3,1>(0,1);
    Eigen::Vector3d dc3 = R.block<3,1>(0,2);
    res.block<3,1>(0,4) = -dc3;
    res.block<3,1>(0,5) = dc2;
    res.block<3,1>(3,3) = dc3;
    res.block<3,1>(3,5) = -dc1;
    res.block<3,1>(6,3) = -dc2;
    res.block<3,1>(6,4) = dc1;
    res.block<3,3>(9,0) = R;
    return res;
};
} // namespace lie_algebra