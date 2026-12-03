# Copyright (c) 2026 Aaron Kurda
# SPDX-License-Identifier: MIT
from dataclasses import dataclass, field

@dataclass
class DataloaderConfig:
    type: str = "KITTI"
    base_dir: str = "/path/to/dataset/" # Base dir of the dataset
    seq : str = "00" # Sequence to load form the dataset, In case of type=Rosbag, this only affects the name of the output file
    min_range: float = 3.0 # Minimum range of the lidar, point below this threshold are removed
    max_range: float = 250# Maximum range of the lidar, points above this threshold are removed
    correct: bool = True # Only used in KITTI dataloader
    helipr_lidar: str = "Ouster" # Only used by helipr dataloader to decide the lidar to use
    rosbag_lidar_topic: str = "" # Only used by the Rosbag dataloader

@dataclass
class PreprocessingConfig:
    deskew: bool = False # Enable/Disable deskewing using constant velocity motion model
    subsampling_strategy: str = "voxel"
    voxelsize_1: float = 0.4 # Only used for subsampling_strategy=voxel, Voxelsize for first downsampling
    voxelsize_2: float = 1.8 # Only used for subsampling_strategy=voxel, voxelsize for second downsampling
    motion_model: str = "constant_velocity" # Motion model to use for initial ICP estimate

@dataclass
class RegistrationConfig:
    adaptive_threshold: bool = True    # Usage of adaptive_threshold (similar to KISS-ICP), set to False to use constant threshold
    min_motion_threshold: float = 0.1 # Threshold of minimum motion so that the error contributes to the adaptive threshold
    tau: float = 1.0 # initial/constant tau parameter used by the robust kernel
    max_matching_distance: float = 3.0 # initial/constant maximum matching distance for ICP correspondences
    max_icp_iterations: int = 100 # Maximum number of ICP iterations
    min_icp_magnitude: float = 1E-5 # Early termination criterion for ICP
    min_num_correspondences: int = 300 # Minimum number of correspondences to form a constraint
    adaptive_min_num_correspondeces_factor: float = 0.5 # Disabled if <= 0, sets the min_num_correspondences adatively based on the number of correspondences between the current scan and the last keyframe
    levenberg_alpha: float = 1 # Used by the (Levenberg-Marquardt) optimizer in ICP, we use alpha=1,lambda=0 -> Gauß-Newton
    levenberg_lambda: float = 0 # Used by the (Levenberg-Marquardt) optimizer in ICP, we use alpha=1,lambda=0 -> Gauß-Newton
    outer_threads: int = 5 # Number of threads for the outer parallelization, how many ICP registration are performed in parallel
    inner_threads: int = 4 # Number of threads for the inner parallelization, how many threads are used inside one ICP registration

@dataclass
class MappingConfig:
    voxelsize: float = 0.5 # voxelsize of the map
    max_points_per_voxel: int = 5 # maximum number of points per voxel
    min_keyframe_distance: float = None # minimum distance between two consecutive keyframes, Auto-resolved from mapping.max_keyframe_distance if None
    max_keyframe_distance: float = None # minimum distance between two consecutive keyframes, Auto-resolved from dataloader.max_range if None
    voxel_prune_distance: float = -1.0 # Disbaled if <= 0, only used for ablation study, if set to > 0, all keyframe will be pruned from points that are further away from the current pose estimate that voxel_prune_distance

@dataclass
class PoseGraphConfig:
    gating_distance: float = 0.5 # Hard threshold/distance where constraints stop contributing to the optimization
    max_iterations: int = 100 # Maximum iterations of the graph optimization
    min_optimization_magnitude: float = 1E-5 # Early termination criterion of graph optimization
    tau: float = 0.5 # robust kernel parameter for graph optimization
    optimize: bool = True # Enable/Disable pose graph optimization entirely
    only_last: bool = False # only enable the optimization of the most recent pose

@dataclass
class Config:
    # Fields for the dataloader
    dataloader: DataloaderConfig = field(default_factory=DataloaderConfig)
    preprocessing: PreprocessingConfig = field(default_factory=PreprocessingConfig)
    registration: RegistrationConfig = field(default_factory=RegistrationConfig)
    mapping: MappingConfig = field(default_factory=MappingConfig)
    posegraph: PoseGraphConfig = field(default_factory=PoseGraphConfig)