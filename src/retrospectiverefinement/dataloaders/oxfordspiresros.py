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
import sys

class OxfordSpiresRos(Dataloader):
    def __init__(self,config:DataloaderConfig):
        super().__init__(config)

        try:
            from rosbags.highlevel import AnyReader
        except ModuleNotFoundError:
            print('rosbags library not installed, run "pip install -U rosbags"')
            sys.exit(1)

        self.files = glob.glob(str(Path(self.config.base_dir).joinpath(self.config.seq).joinpath("raw").joinpath("ros2bag").joinpath("*").joinpath("*.db3")))
        self.files = [Path(e) for e in self.files]
        self.bag = AnyReader(self.files)
        self.id = 0
        self.topic = "/hesai/pandar"

        self.bag.open()
        #self.topic = self.check_topic(self.config.rosbag_lidar_topic)
        self.length = self.bag.topics[self.topic].msgcount
        # limit connections to selected topic
        self.connections = [x for x in self.bag.connections if x.topic == self.topic]
        self.msgs = self.bag.messages(connections=self.connections)

    def __getitem__(self,id):
        from python.tools.point_cloud2 import read_points
        connection, timestamp, rawdata = next(self.msgs)
        msg = self.bag.deserialize(rawdata, connection.msgtype)
        data = read_points(msg,["x","y","z","timestamp"])
        data = np.array(data.tolist(),float)

        mask = np.any(np.isnan(data),axis=-1)
        data = data[~mask]
        points = data[:,:3]
        timestamps = data[:,3]
        timestamps = (timestamps - np.min(timestamps)) / (np.max(timestamps) - np.min(timestamps)) # timestamps are kinda weird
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

        _poses = np.genfromtxt(str(Path(self.config.base_dir).joinpath(self.config.seq).joinpath("processed").joinpath("trajectory").joinpath("gt-tum.txt")),float).reshape((-1,8))
        Ts = np.full((_poses.shape[0],4,4),0,float)
        Ts[:,-1,-1] = 1
        Ts[:,:3,-1] = _poses[:,1:4]
        Ts[:,:3,:3] = Rotation.from_quat(_poses[:,4:],scalar_first=False).as_matrix()
        
        timestamps = _poses[:,0]
        lidar_timestamps = np.array([int(str(Path(e).stem).replace(".","")) for e in self.lidar_files])
        Ts = Ts[closest_searchsorted(timestamps,lidar_timestamps)]
        return Ts
