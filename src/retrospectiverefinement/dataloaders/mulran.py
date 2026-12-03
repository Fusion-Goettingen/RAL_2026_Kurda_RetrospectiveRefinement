# Copyright (c) 2026 Aaron Kurda
# SPDX-License-Identifier: MIT
from retrospectiverefinement.dataloaders.Dataloader import Dataloader
from retrospectiverefinement.config import Config
import glob 
from pathlib import Path
import numpy as np
from retrospectiverefinement.config import DataloaderConfig
from retrospectiverefinement._core import _Vector3fVector
from functools import lru_cache

@lru_cache
def get_timestamps():
    H = 64
    W = 1024
    return np.floor(np.arange(H * W) / H) / W

class MulRan(Dataloader):
    def __init__(self,config:DataloaderConfig):
        super().__init__(config)
        self.lidar_files = glob.glob(str(Path(self.config.base_dir).joinpath(self.config.seq).joinpath("Ouster").joinpath("*.bin")))
        self.lidar_files.sort()
        self.length = len(self.lidar_files)

        self.id = 0

    def __getitem__(self,id):
        timestamp = int(Path(self.lidar_files[id]).stem)
        data = np.fromfile(self.lidar_files[id],dtype=np.float32).reshape((-1,4))
        timestamps = get_timestamps()
        if len(data) != len(timestamps):
            timestamps = np.zeros(len(data))
        mask = np.any(np.isnan(data),axis=-1)
        data = data[~mask]
        timestamps = timestamps[~mask]
        points = data[:,:3]

        dist = np.linalg.norm(points,axis=-1)
        mask = np.logical_and(dist > self.config.min_range, dist < self.config.max_range)
        points = np.ascontiguousarray(points[mask],dtype=np.float32)
        timestamps = np.ascontiguousarray(timestamps[mask],dtype=np.float64)

        # Some frames are entirely empty, (Sejong last frame for expamle, we catch that here)
        ret_dist = float(min(np.max(dist),self.config.max_range)) if len(dist) > 0 else self.config.max_range
        return timestamp, _Vector3fVector(points), timestamps, ret_dist

    def gt_poses(self):
        # Partly taken from KISS-ICP
        # https://github.com/prbonn/kiss-icp
        """MuRan has more poses than scans, therefore we need to match 1-1 timestamp with pose"""
        def read_csv(poses_file: str):
            poses = np.loadtxt(poses_file, delimiter=",")
            timestamps = poses[:, 0]
            poses = poses[:, 1:]
            n = poses.shape[0]
            poses = np.concatenate(
                (poses, np.zeros((n, 3), dtype=np.float32), np.ones((n, 1), dtype=np.float32)),
                axis=1,
            )
            poses = poses.reshape((n, 4, 4))  # [N, 4, 4]
            return poses, timestamps
        
        def closest_searchsorted(a, v):
            ii_right = np.searchsorted(a,v)
            ii_right = np.clip(ii_right,0,len(a)-1)
            ii_left = ii_right - 1
            ii_left = np.clip(ii_left,0,len(a)-1)
            dt_left = np.abs(v - a[ii_left])
            dt_right = np.abs(v - a[ii_right])
            ii = np.full(ii_left.shape,-1,int)
            ii[dt_left <= dt_right] = ii_left[dt_left <= dt_right]
            ii[dt_right < dt_left] = ii_right[dt_right < dt_left]
            return ii

        def calibration():
            T_lidar_to_base = np.array(
                [
                    [-9.9998295e-01, -5.8398386e-03, -5.2257060e-06, 1.7042000e00],
                    [5.8398386e-03, -9.9998295e-01, 1.7758769e-06, -2.1000000e-02],
                    [-5.2359878e-06, 1.7453292e-06, 1.0000000e00, 1.8047000e00],
                    [0.0000000e00, 0.0000000e00, 0.0000000e00, 1.0000000e00],
                ]
            )
            T_base_to_lidar = np.linalg.inv(T_lidar_to_base)
            return T_lidar_to_base, T_base_to_lidar

        # Read the csv file
        poses_path = str(Path(self.config.base_dir).joinpath(self.config.seq).joinpath("global_pose.csv"))
        poses, timestamps = read_csv(poses_path)
        # Extract only the poses that has a matching Ouster scan
        scan_timestamps = np.array([int(Path(e).stem) for e in self.lidar_files])
        poses = poses[closest_searchsorted(timestamps,scan_timestamps)]
        # Convert from global coordinate poses to local poses
        first_pose = poses[0, :, :]
        poses = np.linalg.inv(first_pose) @ poses
        T_lidar_to_base, T_base_to_lidar = calibration()
        return T_lidar_to_base @ poses @ T_base_to_lidar
