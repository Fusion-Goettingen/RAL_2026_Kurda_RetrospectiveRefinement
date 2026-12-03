from experiment_utils import PROJECT_ROOT, launch_with_params, KITTI_BASE_DIR, MULRAN_BASE_DIR, ODYSSEY_BASE_DIR


for seq in ["00","01","02","03","04","05","06","07","08","09","10"]:
    out_path = PROJECT_ROOT / "out" / "baseline" / "kitti" / f"{seq}"
    config_path = PROJECT_ROOT / "configs" / "default.yaml"
    params = [
        "-o", out_path,
        "-c", config_path,
        "--dataloader.type", "KITTI",
        "--dataloader.base_dir", KITTI_BASE_DIR,
        "--dataloader.seq", seq,
        "--dataloader.max_range", 80,
        "--preprocessing.deskew", False,
        "-v"
    ]
    try:
        launch_with_params(params,out_path)
    except Exception as e:
        print(e)


for traj in ["DCC","KAIST","Riverside","Sejong"]:
    for rep in ["01","02","03"]:
        seq = f"{traj}{rep}"
        out_path = PROJECT_ROOT / "out" / "baseline" / "mulran" / f"{seq}"
        config_path = PROJECT_ROOT / "configs" / "default.yaml"
        params = [
            "-o", out_path,
            "-c", config_path,
            "--dataloader.type", "MulRan",
            "--dataloader.base_dir", MULRAN_BASE_DIR,
            "--dataloader.seq", seq,
            "--dataloader.max_range", 240,
            "--preprocessing.deskew", True
        ]
        try:
            launch_with_params(params,out_path)
        except Exception as e:
            print(e)


for traj in ["Beltway", "CountryRoad", "ForestRoad", "Highway", "HighwayTunnel", "InnerCity", "Marketplace", "ParkingGarage", "Suburb", "Theater", "Tunnel", "UndergroundCarPark"]:
    for rep in ["1","2","3"]:
        seq = f"{traj}{rep}"
        out_path = PROJECT_ROOT / "out" / "baseline" / "odyssey" / f"{seq}"
        config_path = PROJECT_ROOT / "configs" / "default.yaml"
        params = [
            "-o", out_path,
            "-c", config_path,
            "--dataloader.type", "Odyssey",
            "--dataloader.base_dir", ODYSSEY_BASE_DIR,
            "--dataloader.seq", seq,
            "--dataloader.max_range", 250,
            "--preprocessing.deskew", True
        ]
        try:
            launch_with_params(params,out_path)
        except Exception as e:
            print(e)