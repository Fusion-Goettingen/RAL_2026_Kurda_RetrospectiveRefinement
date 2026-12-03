# Copyright (c) 2026 Aaron Kurda
# SPDX-License-Identifier: MIT
import retrospectiverefinement._core as core
import numpy as np
from retrospectiverefinement.config_parser import Config

class Pipeline:
    def __init__(self, config: Config):
        self.config = config
        self.keyframe_ids = []
        self.keyframe_poses = []
        self.keyframe_maps = []
        self.pose_estimates = []
        self.graph = core.PoseGraph()

    def register(self,timestamp, points, point_timestamps, max_distance):
        if self.config.registration.adaptive_threshold:
            mean_squarred_displacement, _ , num_edges = self.graph.computeSigma(self.config.dataloader.max_range,self.config.registration.min_motion_threshold)
            if num_edges > 0:
                root_mean_squarred_displacement = float(np.sqrt(mean_squarred_displacement))
                self.config.registration.tau = root_mean_squarred_displacement / 3.0
                self.config.registration.max_matching_distance = root_mean_squarred_displacement * 3.0


        points_down_1, points_down_2 = self.preprocess(points,point_timestamps)

        # Create keyframe is none present, and return
        if len(self.keyframe_ids) == 0:
            current_node = self.graph.emplaceNode(core.SE3())
            self.keyframe_ids.append(current_node.id)
            self.keyframe_poses.append(current_node.pose)
            map = core.VoxelHashMap3f(self.config.mapping.voxelsize,self.config.mapping.max_points_per_voxel)
            map.insertPoints(points_down_1)
            self.keyframe_maps.append(map)
            self.pose_estimates.append(current_node.pose)
            return
        
        predicted_pose = self.predict_pose()
        relative_predicted_poses = [e.inv() * predicted_pose for e in self.keyframe_poses]
        rc = self.config.registration
        # results is a list of SE3d, JTJ, JTr, size_t, size_t (pose, JTJ, JTr, iterations, num_correspondences)
        results = core.ICP_all(points_down_2, relative_predicted_poses, self.keyframe_maps,rc.tau,rc.max_matching_distance,rc.max_icp_iterations,rc.min_icp_magnitude,rc.min_num_correspondences,rc.levenberg_alpha,rc.levenberg_lambda,rc.outer_threads,rc.inner_threads)

        # Updating min_num_correspondences if set of adaptive
        if self.config.registration.adaptive_min_num_correspondeces_factor > 0.0:
            self.config.registration.min_num_correspondences = int(self.config.registration.adaptive_min_num_correspondeces_factor * results[-1][4])

        # Creating node at the best initial guess
        current_node = self.graph.emplaceNode(self.keyframe_poses[-1] * results[-1][0] * relative_predicted_poses[-1])
        # Creating current edges
        for i, result in enumerate(results):
            T, JTJ, JTr, iterations, num_corrs = result
            if num_corrs < self.config.registration.min_num_correspondences:
                continue
            from_id = self.keyframe_ids[i]
            relative_pose = T * relative_predicted_poses[i]

            information = np.diag(np.diag(JTJ) + 0.01) # Adding a small regularization to stabilize pose graph optimization
            Adj = relative_pose.Adj()
            information_adj = Adj.T @ information @ Adj
            information_adj = 0.5 * (information_adj + information_adj.T)
            
            self.graph.emplaceEdge(from_id, current_node.id, relative_pose, information_adj,(relative_predicted_poses[i].inv() * relative_pose).plog(), max_distance)
            
        if self.config.posegraph.optimize:
            self.graph.optimize(self.config.posegraph.gating_distance, self.config.posegraph.tau, self.config.posegraph.min_optimization_magnitude, self.config.posegraph.max_iterations,self.config.posegraph.only_last)
        
        opitimized_nodes = self.graph.nodes()
        opitimized_poses = np.array([e.pose for e in opitimized_nodes])

        opitimized_ids = np.array([e.id for e in opitimized_nodes])
        current_node = opitimized_nodes[-1]
        self.pose_estimates.append(current_node.pose)
        self.keyframe_poses = opitimized_poses[np.searchsorted(opitimized_ids, self.keyframe_ids)].tolist()

        # Check if we want to to remove current_node from graph and insert point into last keyframe
        relative_pose = self.keyframe_poses[-1].inv() * current_node.pose
        if np.linalg.norm(relative_pose.plog()[:3]) < self.config.mapping.min_keyframe_distance:
            self.keyframe_maps[-1].insertPointsAt(points_down_1,relative_pose)
        else:
            self.keyframe_ids.append(current_node.id)
            map = core.VoxelHashMap3f(self.config.mapping.voxelsize,self.config.mapping.max_points_per_voxel)
            map.insertPoints(points_down_1)
            self.keyframe_maps.append(map)
            self.keyframe_poses.append(current_node.pose)


        # Check if we have to remove old nodes
        relative_pose = self.keyframe_poses[0].inv() * current_node.pose
        if np.linalg.norm(relative_pose.plog()[:3]) > self.config.mapping.max_keyframe_distance:
            # We remove all nodes until the next keyframe
            self.graph.removeEdgesUntilFromToNodeById(self.keyframe_ids[1]-1)
            self.graph.removeNodesUntilId(self.keyframe_ids[1]-1)
            del self.keyframe_ids[0]
            del self.keyframe_maps[0]
            del self.keyframe_poses[0]

        if self.config.mapping.voxel_prune_distance > 0:
            for keyframe_pose, keyframe_map in zip(self.keyframe_poses, self.keyframe_maps):
                relative_pose = keyframe_pose.inv() * current_node.pose
                keyframe_map.pruneDistantVoxels(relative_pose,self.config.mapping.voxel_prune_distance)        

    def preprocess(self, points, point_timestamps):
        """
        Preprocesses the current point cloud. Applies deskewing and subsampling.
        """
        motion = self.predict_motion()
        if self.config.preprocessing.deskew:
            core.deskew(points, point_timestamps, motion, 30)

        if self.config.preprocessing.subsampling_strategy == "voxel":
            points_down_1 = core.subsample_voxel(points,self.config.preprocessing.voxelsize_1,1)
            points_down_2 = core.subsample_voxel(points_down_1,self.config.preprocessing.voxelsize_2,1)
        else:
            raise ValueError("Unrecognized value for preprocessing.subsampling_strategy: " + self.config.preprocessing.subsampling_strategy)
        
        return points_down_1, points_down_2
    
    def predict_motion(self):
        if len(self.pose_estimates) >= 2:
            return self.pose_estimates[-2].inv() * self.pose_estimates[-1]
        return core.SE3()
    
    def predict_pose(self):
        """
        Constant velocity motion prediction
        """
        if self.config.preprocessing.motion_model == "constant_velocity":
            if len(self.pose_estimates) >= 2:
                motion = self.predict_motion()
            else:
                motion = core.SE3()
        elif self.config.preprocessing.motion_model == "constant":
            motion = core.SE3()
        else:
            raise Exception(f"Unrecognized argument for preprocessing.motion_model: {self.config.preprocessing.motion_model}")
        
        return self.pose_estimates[-1] * motion
        

