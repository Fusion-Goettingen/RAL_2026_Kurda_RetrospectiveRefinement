import subprocess
from pathlib import Path
import shutil
import numpy as np
import yaml
import os
import getpass

PROJECT_ROOT = Path(__file__).resolve().parent.parent
SCRIPT = "retrospectiverefinement"

LAUNCH_CMD_PREFIX = [SCRIPT]
def construct_launch_cmd(params):
    return [*map(str, LAUNCH_CMD_PREFIX)] + [*map(str, params)]

def check_success(file_path):
    yaml_path = Path(file_path).with_suffix(".yaml")
    if not yaml_path.exists():
        return False
    
    with open(yaml_path, "r") as f:
        summary = yaml.safe_load(f)

    return summary["report"]["status"] == "SUCCESS"

def launch_local(params,out_path):
    out_path = Path(out_path).with_suffix(".log")
    out_path.parent.mkdir(parents=True, exist_ok=True)
    if check_success(out_path):
        print(f"Experiment at", out_path, "already successful! Skipping") 
        return 
    
    # On local, divert stdout to file for log file
    kwargs = {}
    kwargs["check"] = True
    
    with open(str(Path(out_path).with_suffix(".log")), "w") as f:
        kwargs["stdout"] = f
        kwargs["stderr"] = subprocess.STDOUT
        print(" ".join(construct_launch_cmd(params)))
        return subprocess.run(
            construct_launch_cmd(params),
            **kwargs)

def launch_with_params(params):
    pass # launch will be overwritted later, for syntax highlighting


KITTI_BASE_DIR = f"/path/to/KITTI-odometry"
MULRAN_BASE_DIR = f"/path/to/MulRan"
ODYSSEY_BASE_DIR = f"/path/to/odyssey_rev1"
KITTI_BASE_DIR = f"/run/media/aaron/dataset-ssd/datasets/KITTI-odometry"
MULRAN_BASE_DIR = f"/run/media/aaron/dataset-ssd/datasets/MulRan"
ODYSSEY_BASE_DIR = f"/run/media/aaron/dataset-ssd/datasets/odyssey_rev1"

launch_with_params = launch_local