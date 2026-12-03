# Copyright (c) 2026 Aaron Kurda
# SPDX-License-Identifier: MIT
from retrospectiverefinement.dataloaders.Dataloader import Dataloader
from retrospectiverefinement.config import Config
import glob 
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from retrospectiverefinement.config import DataloaderConfig
from retrospectiverefinement._core import _Vector3fVector

def correct_KITTI_pointcloud(points):
    VERTICAL_ANGLE_OFFSET = (0.205 * np.pi) / 180.0
    ups = np.zeros(points.shape, dtype=points.dtype)
    ups[:, -1] = 1
    rotation_vectors = np.cross(points, ups)
    rotation_vectors = rotation_vectors * (
        VERTICAL_ANGLE_OFFSET
        / np.linalg.norm(rotation_vectors, axis=1)[:, np.newaxis]
    )
    Rs = Rotation.from_rotvec(rotation_vectors).as_matrix()
    res = np.einsum("nij,nj->ni", Rs, points).astype(points.dtype)
    return res


class KITTI(Dataloader):
    def __init__(self,config:DataloaderConfig):
        super().__init__(config)
        self.lidar_files = glob.glob(str(Path(self.config.base_dir).joinpath("sequences").joinpath(self.config.seq).joinpath("velodyne").joinpath("*.bin")))
        self.lidar_files.sort()
        self.length = len(self.lidar_files)

        self.id = 0

    def __getitem__(self,id):
        points = np.fromfile(self.lidar_files[id],np.float32).reshape((-1,4))[:,:3]
        if self.config.correct:
            points = correct_KITTI_pointcloud(points)
        dist = np.linalg.norm(points,axis=-1)
        mask = np.logical_and(dist > self.config.min_range, dist < self.config.max_range)
        points = np.ascontiguousarray(points[mask])

        return id, _Vector3fVector(points), np.zeros(points.shape[0],dtype=np.float64), float(min(np.max(dist),self.config.max_range))
    
    def __next__(self):
        res = self[self.id]
        self.id += 1
        return res

    def gt_poses(self):
        # Loading poses from file
        gt_poses_path = str(Path(self.config.base_dir).joinpath("poses").joinpath(f"{self.config.seq}.txt"))
        gt_poses_3x4 = np.genfromtxt(gt_poses_path).reshape((-1,3,4))
        gt_poses = np.zeros((len(gt_poses_3x4),4,4),float)
        gt_poses[:,:3] = gt_poses_3x4
        gt_poses[:,-1,-1] = 1

        # Loading calibration
        calib_path = str(Path(self.config.base_dir).joinpath("sequences").joinpath(self.config.seq).joinpath("calib.txt"))
        with open(calib_path,"r") as f:
            calib_lines = f.readlines()
        calib = np.eye(4)
        calib[:3] = np.fromstring(calib_lines[-1].split(":")[-1],sep=" ",dtype=float).reshape((3,4))

        return np.linalg.inv(calib) @ gt_poses @ calib
        
