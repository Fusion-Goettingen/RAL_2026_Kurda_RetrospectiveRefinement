# Copyright (c) 2026 Aaron Kurda
# SPDX-License-Identifier: MIT
from retrospectiverefinement.dataloaders.Dataloader import Dataloader
from retrospectiverefinement.config import Config
import glob 
from pathlib import Path
import numpy as np
from retrospectiverefinement.config import DataloaderConfig
from retrospectiverefinement._core import _Vector3fVector
from scipy.spatial.transform import Rotation

velodyne_dtype = np.dtype('f4,f4,f4,f4,u2,f4')
velodyne_dtype_time_index = 5
ouster_dtype = np.dtype('f4,f4,f4,f4,u4,u2,u2,u2')
ouster_dtype_time_index = 4

dtypes_dict = {"Velodyne": (velodyne_dtype,velodyne_dtype_time_index), "Ouster":(ouster_dtype,ouster_dtype_time_index)}

class HeLiPR(Dataloader):
    def __init__(self,config:DataloaderConfig):
        super().__init__(config)
        self.lidar_files = glob.glob(str(Path(self.config.base_dir).joinpath(self.config.seq).joinpath("LiDAR").joinpath(self.config.helipr_lidar).joinpath("*.bin")))
        self.lidar_files.sort()
        self.length = len(self.lidar_files)
        self.id = 0

        self.dtype = dtypes_dict[self.config.helipr_lidar][0]
        self.dtype_time_index = dtypes_dict[self.config.helipr_lidar][1]

    def __getitem__(self,id):
        timestamp = int(Path(self.lidar_files[id]).stem)
        data = np.fromfile(self.lidar_files[id],self.dtype)

        data = np.column_stack([
            data[field].astype('f4') for field in data.dtype.names
        ])

        mask = np.any(np.isnan(data),axis=-1)
        data = data[~mask]

        points = data[:,:3]
        timestamps = data[:,self.dtype_time_index] / (1E9 / 10)

        dist = np.linalg.norm(points,axis=-1)
        mask = np.logical_and(dist > self.config.min_range, dist < self.config.max_range)
        points = np.ascontiguousarray(points[mask],dtype=np.float32)
        timestamps = np.ascontiguousarray(timestamps[mask],dtype=np.float64)

        return timestamp, _Vector3fVector(points), timestamps, float(min(np.max(dist),self.config.max_range))
    
    def __next__(self):
        res = self[self.id]
        self.id += 1
        return res

    def gt_poses(self):
        from pyquaternion import Quaternion
        poses_path = str(Path(self.config.base_dir).joinpath(self.config.seq).joinpath("LiDAR_GT").joinpath(f"{self.config.helipr_lidar}.txt"))
        poses = np.loadtxt(poses_path, delimiter=" ")
        timestamps = poses[:,0]
        xyz = poses[:, 1:4]
        rotations = np.array(
            [Rotation.from_quat([x,y,z,w],scalar_first=False).as_matrix() for x, y, z, w in poses[:, 4:]]
        )
        poses = np.eye(4, dtype=np.float64).reshape(1, 4, 4).repeat(rotations.shape[0], axis=0)
        poses[:, :3, :3] = rotations
        poses[:, :3, 3] = xyz

        poses = np.array([np.linalg.inv(poses[0]) @ e for e in poses])
        return poses
