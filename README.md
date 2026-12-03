<div align="center">
    <h1>Online Lidar-Only Odometry with Retrospective Refinement of Overlapping Submaps</h1>
    <a href=""><img src="https://img.shields.io/badge/-C++-blue?logo=cplusplus" /></a>
    <a href=""><img src="https://img.shields.io/badge/Python-3670A0?logo=python&logoColor=ffdd54" /></a>
    <a href=""><img src="https://img.shields.io/badge/Linux-FCC624?logo=linux&logoColor=black" /></a>
    <a href="TODO"><img src="https://img.shields.io/badge/License-MIT-green.svg" alt="License: MIT" /></a>
    <br />
    <br />
    <a href="https://arxiv.org/abs/2503.21293">Paper</a>
    <span>&nbsp;&nbsp;•&nbsp;&nbsp;</span>
    <a href="https://github.com/Fusion-Goettingen/RAL_2026_Kurda_RetrospectiveRefinement#pencil-citation">Citation</a>
    <span>&nbsp;&nbsp;•&nbsp;&nbsp;</span>
    <a href="https://github.com/Fusion-Goettingen/RAL_2026_Kurda_RetrospectiveRefinement#mailbox-contact">Contact</a>
  <br />
  <br />
  <h2>GOLEM</h2>
  <h3>Graph Optimization-based Lidar-only Odometry Method with Retrospective Map Refinement</h3>
</p>



</div>

<details>
<summary> <h2>Install</h2></summary>

### Requirements

GOLEM is developed and tested on Ubuntu 26 with Python 3.12. Building it from source requires:

- Ubuntu 26 (24 may also work)
- Python 3.12 including `venv` and development headers (the core method also works with Python 3.14, but the visualization does not)
- A C++ compiler supporting C++17 and build tools

On Ubuntu 26, install Python 3.12 alongside your existing Python
```sh
sudo apt install software-properties-common -y
sudo add-apt-repository ppa:deadsnakes/ppa -y
sudo apt install python3.12 python3.12-dev python3.12-venv -y
```
and also install build tools
```sh
sudo apt install build-essential
```

### Installation

Clone the repository, create a Python 3.12 virtual environment and install our software:
```sh
git clone https://github.com/Fusion-Goettingen/RAL_2026_Kurda_RetrospectiveRefinement
cd RAL_2026_Kurda_RetrospectiveRefinement

python3.12 -m venv .venv
source .venv/bin/activate
pip install -e .
```
The first installation may take a few minutes because the C++ extension and its dependencies are compiled from source.

</details>

<details>
<summary> <h2>Usage (Basic)</h2></summary>

We provide a simple CLI interface for running our method. The following code executes our method on sequence 04 of the KITTI-odometry dataset:
```sh
KITTI_BASE_DIR=/path/to/kitti
OUT_DIR=./out/baseline
seq=04
python3 src/python/cli.py \
    -o $OUT_DIR/kitti/$seq \
    -c configs/default.yaml \
    --dataloader.type KITTI \
    --dataloader.base_dir $KITTI_BASE_DIR \
    --dataloader.seq $seq \
    --dataloader.max_range 80 \
    --preprocessing.deskew False
```

You can also use the `experiments/run_all.py` script to run our method on many differenty datasets sequentially. For this, adjust the paths in `experiments/experiment_utils.py` to point to your datasets and execute all experiments with `python3 experiments/run_all.py`. The script does not print to stdout. Progress and errors are logged to a `.log` file for later inspection.


</details>

<details>
<summary> <h2>Usage (Advanced)</h2></summary>

<details>
<summary> <h3>Visualization</h2></summary>

GOLEM ships with a custom, interactive OpenGL visualization.

### System dependencies

Install the GLU runtime libraries with:
```sh
sudo apt install libglu1-mesa
```

Then install our software with the optional visualization dependencies:
```sh
pip install -e .[viz]
```

Run the method with the `-v` flag:
```sh
KITTI_BASE_DIR=/path/to/kitti
OUT_DIR=./out/baseline
seq=04
python3 src/python/cli.py \
    -o $OUT_DIR/kitti/$seq \
    -c configs/default.yaml \
    --dataloader.type KITTI \
    --dataloader.base_dir $KITTI_BASE_DIR \
    --dataloader.seq $seq \
    --dataloader.max_range 80 \
    --preprocessing.deskew False \
    -v
```

### Controls

Press the left mouse button and drag the mouse to look around or zoom in and out using the mouse wheel. Other keybinds:
- `R`: Reset camera view
- `ESC`: Close visualization
- `F11`: Screenshot
</details>

<details>
<summary> <h3>Changing parameters</h2></summary>

The CLI tool of our method only requires two arguments; `-o` pointing to the output path and `-c` pointing towards the config file. 
You can manually overwrite any parameter specified in the config file. For example
```sh
python3 src/python/cli.py \
    -o /path/to/out/file \
    -c configs/default.yaml \
    --dataloader.seq 05
```
uses `configs/default.yaml` as a baseline parametrization, and only overrides the `--dataloader.seq` argument with the value 05. See `src/python/config.py` for a complete list of all available fields.
</details>

<details>
<summary> <h3>Custom dataloaders</h2></summary>

Implementing a custom dataloader is easy. Copy an existing dataloader file. Rename the file and the python class inside to your liking, e.g., `MyDataloader` inside `src/python/mydataloader.py`. Modify the `__getitem__` and `__init__` function to your needs. Optionally you can also implement the `gt_poses()` method to enable automatic evaluation at the end of a run.

To execute our method using your dataloader, you now only have to overwrite the `--dataloader.type` argument with the name of your class. Example:

```sh
python3 src/python/cli.py \
    -o /path/to/out/file \
    -c configs/default.yaml \
    --dataloader.type MyDataloader \
```
</details>

</details>

## :pencil: Citation
```
@ARTICLE{kurda26retrospectiverefinement,
  author={Kurda, Aaron and Steuernagel, Simon and Baum, Marcus},
  journal={IEEE Robotics and Automation Letters (RA-L)}, 
  title={{Online Lidar-Only Odometry with Retrospective Refinement of Overlapping Submaps}}, 
  year={2026},
  volume={??},
  number={?},
  pages={???-???},
  keywords={???;???;???},
  doi={???}
}
```

## :bug: Found a Bug or Want to Contribute ?
Feel free to open an [Issue](https://github.com/Fusion-Goettingen/RAL_2026_Kurda_RetrospectiveRefinement) or [Pull Request](https://github.com/Fusion-Goettingen/RAL_2026_Kurda_RetrospectiveRefinement)

## :mailbox: Contact

Aaron Kurda :envelope: aaron.kurda@cs.uni-goettingen.de





