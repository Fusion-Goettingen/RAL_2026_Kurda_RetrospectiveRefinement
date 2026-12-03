# Copyright (c) 2026 Aaron Kurda
# SPDX-License-Identifier: MIT
import time
from retrospectiverefinement.dataloaders.Dataloader import create_dataloader_from_config
from retrospectiverefinement.config_parser import read_config, update_missing_fields
from retrospectiverefinement.config import Config
from retrospectiverefinement.Pipeline import Pipeline
import numpy as np
import yaml
from dataclasses import asdict


def write_summary(path,evaluate=False):
    rpe_100 = float("nan")
    kitti = float("nan")
    if evaluate and dataloader.gt_poses() is not None:
        try:
            from retrospectiverefinement.evaluation.kitti_metric import KITTI_metric
            from retrospectiverefinement.evaluation.metrics import RPE
            gt_poses = dataloader.gt_poses()
            es_poses = np.array([e.matrix() for e in pip.pose_estimates])

            if len(gt_poses) > len(es_poses):
                raise Exception(f"More GT poses than estimates: # GT poses = {len(gt_poses)} # estimates =  {len(es_poses)}")
            elif len(gt_poses) < len(es_poses):
                raise Exception(f"Less GT poses than estimates: # GT poses = {len(gt_poses)} # estimates =  {len(es_poses)}")
            
            rpe_100 = float(np.mean(RPE(gt_poses,es_poses,length=100,relation="translation")))
            kitti = float(np.mean(KITTI_metric(gt_poses,es_poses)[:,4]))
        except Exception as e:
            print("Failed caluclating metrics.", e)
            rpe_100 = str(e)
            kitti = str(e)

    summary = {
        "config": asdict(config),
        "report": {
            "frames_processed": frames_processed,
            "total_time_sec": time_sum,
            "fps": fps,
            "status": status,
            "rpe_100":rpe_100,
            "kitti": kitti
        },
    }

    with open(path, "w") as f:
        yaml.safe_dump(summary, f, sort_keys=False)

def to_kitti_format(pose):
    return " ".join([*map(str, pose[:3].astype(float).flatten())]) + "\n"


def main():
    import argparse
    from tqdm import tqdm
    from pathlib import Path
    from retrospectiverefinement.config_overrides import parse_overrides, apply_overrides

    # Making these global for the write summary method
    global pip, dataloader, config, frames_processed, time_sum,fps,status

    parser = argparse.ArgumentParser(prog='Pipeline', description='Lidar Odometry Pipeline')

    parser.add_argument("-o", "--out_path", required=True)
    parser.add_argument("-c", "--config", required=True)
    parser.add_argument('-v',"--visualize", action='store_true')
    args, unknown = parser.parse_known_args()
    
    out_path = Path(args.out_path).with_suffix(".txt")
    summary_path = out_path.with_suffix(".yaml")
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_file = out_path.open("w")

    config = read_config(args.config)
    overrides = parse_overrides(unknown)
    apply_overrides(config,overrides)
    update_missing_fields(config)
    dataloader = create_dataloader_from_config(config.dataloader)
    pip = Pipeline(config)

    viz_queue = None
    viz_process = None
    if args.visualize:
        from retrospectiverefinement.visualization.vizualization import visualization_worker
        from multiprocessing import Queue, Process, Event
        viz_queue = Queue(maxsize=10)
        viz_exit_event = Event()
        viz_process = Process(
            target=visualization_worker,
            args=(viz_queue, viz_exit_event),
        )
        viz_process.start()
        
    # Running the pipeline
    status = "RUNNING"
    time_sum = 0.0
    frames_processed = 0
    fps = 0
    write_summary(summary_path)
    for timestamp, points, point_timestamps, max_distance in tqdm(dataloader, desc="Processing", unit="frame"):
        time_start = time.perf_counter()
        pip.register(timestamp,points,point_timestamps, max_distance)
        process_time = time.perf_counter() - time_start
        time_sum += process_time
        frames_processed += 1

        current_pose = pip.pose_estimates[-1]
        current_pose_matrix = current_pose.matrix()
        out_line = to_kitti_format(current_pose_matrix)
        out_file.write(out_line)
        
        if viz_process and not viz_exit_event.is_set():
            graph_nodes = {e.id: e.pose.matrix() for e in pip.graph.nodes()}
            viz_queue.put(("poses", graph_nodes))
            viz_queue.put(("pointcloud", (pip.keyframe_ids[-1],np.array(pip.keyframe_maps[-1].points()),None)))
            viz_queue.put(("camera_target",current_pose_matrix[:3, -1]))
            viz_queue.put(("delete",pip.keyframe_ids))

            absolute_dot_positions = []
            for e in pip.graph.edges():
                absolute_dot_position = (graph_nodes[e.fromID] @ e.constraint.matrix())[:3,-1]
                absolute_dot_positions.append(absolute_dot_position)

            absolute_dot_positions = np.array(absolute_dot_positions)

            viz_queue.put(("constraints",absolute_dot_positions))


    status = "SUCCESS"
    fps = frames_processed / time_sum

    out_file.flush()
    out_file.close()
    write_summary(summary_path,True)

    #Terminating visualization
    if viz_process:
        viz_exit_event.set()
        viz_process.terminate()
        viz_process.join()
        if viz_queue:
            viz_queue.close()
            viz_queue.join_thread()


if __name__ == "__main__":
    main()

    
