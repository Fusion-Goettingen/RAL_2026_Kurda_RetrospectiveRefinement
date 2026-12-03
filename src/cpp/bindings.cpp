//Copyright (c) 2026 Aaron Kurda
//SPDX-License-Identifier: MIT
#include <pybind11/eigen.h>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <pybind11/stl_bind.h>
#include <pybind11/complex.h>

#include <Eigen/Dense>
#include <sophus/se3.hpp>
#include "posegraph/GraphTypes.hpp"
#include "posegraph/Graph.hpp"
#include "posegraph/Node.hpp"
#include "posegraph/Edge.hpp"

#include "VoxelHashMap3T.hpp"
#include "registration.hpp"
#include "subsampling.hpp"
#include "stl_vector_eigen.h"

PYBIND11_MAKE_OPAQUE(std::vector<Eigen::Vector3f>);

//Shorthand for performing N separate icp registrations of the same frame to different maps
std::vector<registration::ResultType> ICP_all(vector<Eigen::Matrix<float,3,1>> &frame,
                const std::vector<Sophus::SE3d>& poses,
                const std::vector<VoxelHashMap3T<float>*>& maps,
                double tau,
                double max_corrs_dist,
                size_t max_ICP_iters,
                double min_transf_magn,
                size_t min_num_correspondences,
                double alpha=1,
                double lambda=0,
                size_t outer_threads=4,
                size_t inner_threads=4) {
    
    std::vector<registration::ResultType> results(maps.size());

    #pragma omp parallel for num_threads(outer_threads) schedule(dynamic, 1)
    for(size_t i=0; i<maps.size();++i) {
        auto _frame = frame;
        util::transform_points(_frame,poses[i],inner_threads);
        results[i] = registration::ICP(_frame,maps[i],tau,max_corrs_dist,max_ICP_iters,min_transf_magn,min_num_correspondences,alpha,lambda,inner_threads);
    }
    return results;
};


namespace py = pybind11;
using namespace py::literals;

PYBIND11_MODULE(_core, m) {
    // This code is a modified version of KISS-ICP
    auto vector3fvector = pybind_eigen_vector_of_vector<Eigen::Matrix<float,3,1>>(
        m, "_Vector3fVector", "std::vector<Eigen::Matrix<float,3,1>>",
        py::py_array_to_vectors_float<Eigen::Matrix<float,3,1>>);

    // Stuff for the Graph
    // SE3
    py::class_<graph::SE3>(m, "SE3")
        .def(py::init<>())
        .def(py::init<const Eigen::Matrix4d&>())
        .def(py::init<const Eigen::Matrix3d&,const Eigen::Vector3d&>())
        .def("inv", &graph::SE3::inverse)
        .def("log", &graph::SE3::log)
        .def("plog", &lie_algebra::plog)
        .def("exp", &graph::SE3::exp)
        .def("pexp", &lie_algebra::pexp)
        .def("matrix", &graph::SE3::matrix)
        .def("Adj", [](graph::SE3 &g) {
            return g.Adj();
            })
        .def("__mul__", [](const graph::SE3& a, const graph::SE3& b) {
            return a * b;
        });

    // Node
    py::class_<graph::Node>(m, "Node")
        .def_property_readonly("id", [](const graph::Node &n) { return n.id_; })
        .def_property_readonly("pose", [](const graph::Node &n) { return n.pose_; });

    // Edge
    py::class_<graph::Edge>(m, "Edge")
        .def_property_readonly("fromID",[](graph::Edge &e) { return e.from_;})
        .def_property_readonly("toID",[](graph::Edge &e) { return e.to_;})
        .def_property_readonly("constraint",[](graph::Edge &e) { return e.constraint_;})
        .def_property_readonly("information",[](graph::Edge &e) { return e.information_;})
        .def_property_readonly("icp_correction",[](graph::Edge &e) { return e.icp_correction_;});

    // PoseGraph
    py::class_<graph::PoseGraph>(m, "PoseGraph")
        .def(py::init<>())
        .def("nodes",
            [](graph::PoseGraph &g) {
                std::vector<graph::Node> res;
                res.reserve(g.nodes_.size());
                for(auto node: g.nodes_) {
                    res.push_back(node);
                }
                return res;
            })
        .def("edges",
            [](graph::PoseGraph &g) {
                std::vector<graph::Edge> res;
                res.reserve(g.edges_.size());
                for(auto edge: g.edges_) {
                    res.push_back(edge);
                }
                return res;
            })
        .def("node", [](graph::PoseGraph &g, size_t index) {
            return g.nodes_[index];
            })
        .def("edge", [](graph::PoseGraph &g, size_t index) {
            return g.edges_[index];
            })
        .def("emplaceNode", [](graph::PoseGraph &g, const graph::SE3& pose) {
                auto node = g.emplaceNode(pose);
                return node;
            })
        .def("emplaceEdge", [](graph::PoseGraph &g, int fromId, int toId, const graph::SE3& measurement, const graph::Matrix6d& information, const graph::Vector6d& icp_correction, double max_distance) {
                auto edge = g.emplaceEdge(fromId, toId, measurement, information, icp_correction, max_distance);
                return edge;
            })
        .def("removeNodeById",&graph::PoseGraph::removeNodeById)
        .def("removeNodesUntilId",&graph::PoseGraph::removeNodesUntilId)
        .def("removeEdgesFromToNodeById",&graph::PoseGraph::removeEdgesFromToNodeById)
        .def("removeEdgesUntilFromToNodeById",&graph::PoseGraph::removeEdgesUntilFromToNodeById)
        .def("optimize", &graph::PoseGraph::optimize)
        .def("printNodes", &graph::PoseGraph::printNodes)
        .def("printEdges", &graph::PoseGraph::printEdges)
        .def("computeSigma", &graph::PoseGraph::computeSigma);


    // Stuff for the registrations
    py::class_<VoxelHashMap3T<float>>(m, "VoxelHashMap3f")
            .def(py::init<float,size_t>())
            .def("points",&VoxelHashMap3T<float>::points)
            .def("insertPoints",&VoxelHashMap3T<float>::insertPoints)
            .def("insertMap",&VoxelHashMap3T<float>::insertMap)
            .def("insertPointsAt",&VoxelHashMap3T<float>::insertPointsAt)
            .def("insertMapAt",&VoxelHashMap3T<float>::insertMapAt)
            .def("pruneDistantVoxels", &VoxelHashMap3T<float>::pruneDistantVoxels)
            .def("insertMapAtRaw",&VoxelHashMap3T<float>::insertMapAtRaw); //Only used by the ablation study

    m.def("ICP",&registration::ICP);
    m.def("ICP_all",&ICP_all);
    m.def("ICP_MC",&registration::ICP_MC);


    m.def("transform_points",&util::transform_points<float>);
    m.def("calculate_weights",&util::calculate_weights);
    m.def("deskew",&util::deskew<float>);

    m.def("subsample_voxel",&subsampling::subsample_voxel<float>);
}