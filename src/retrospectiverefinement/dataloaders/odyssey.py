# Copyright (c) 2026 Aaron Kurda
# SPDX-License-Identifier: MIT
from retrospectiverefinement.dataloaders.Dataloader import Dataloader
from retrospectiverefinement.config import Config
import glob 
from pathlib import Path
import numpy as np
from retrospectiverefinement.config import DataloaderConfig
from retrospectiverefinement._core import _Vector3fVector

class Odyssey(Dataloader):
    def __init__(self,config:DataloaderConfig):
        super().__init__(config)
        self.lidar_files = glob.glob(str(Path(self.config.base_dir).joinpath(self.config.seq).joinpath("ouster").joinpath("*.bin")))
        self.lidar_files.sort()
        self.length = len(self.lidar_files)

        self.id = 0

    def __getitem__(self,id):
        timestamp = int(Path(self.lidar_files[id]).stem)
        data = np.fromfile(self.lidar_files[id],np.float32).reshape((-1,6))
        mask = np.any(np.isnan(data),axis=-1)
        data = data[~mask]
        points = data[:,:3]
        timestamps = data[:,3] / (1E9 / 10)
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
        poses_3x4 = np.genfromtxt(str(Path(self.config.base_dir).joinpath(self.config.seq).joinpath("refsys").joinpath("ground_truth_poses.txt")),float).reshape((-1,3,4))
        poses = np.zeros((len(poses_3x4),4,4),float)
        poses[:,:3] = poses_3x4
        poses[:,-1,-1] = 1
        return poses
