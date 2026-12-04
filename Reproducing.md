
### Docker
```bash
xhost +local:docker; docker run -u root --gpus all --runtime=nvidia -it --rm  -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix  -v /mnt/DATA/datasets:/data -v /home/yanwei/slam_ws/src/opensource/dp/MAC-VO:/home/macvo/workspace macvo:latest
```

### EuRoC

- Running
```bash
cd workspace
# Single Sequence
python3 MACVO.py --odom Config/Experiment/MACVO/MACVO_evaluate.yaml --data Config/Sequence/EuRoC_MH01.yaml

# Mapping
python3 MACVO.py --odom Config/Experiment/MACVO/MACVO_mapping.yaml --data Config/Sequence/EuRoC_MH01.yaml --noeval

# Multiple Sequence
python3 Experiment_MACVO.py --config Config/Experiment/MACVO/MACVO_evaluate.yaml

# To enable visualization, add `--useRR`
# To disable evaluation online, add `--noeval`


```

- Evaluation
```bash
# MAC-VO (MAC-VO convert poses to body frame if extrinsic provided)
# Single Sequence
python3 -m Evaluation.EvalSeq --spaces Results/MACVO_evaluate\@MH01/06_06_041831\

# Multiple Sequences
python3 -m Evaluation.EvalSeq --dir Results/MACVO_evaluate/06_06_054355/
# python3 -m Evaluation.EvalSeq --spaces Results/MACVO_evaluate\@MH01/06_06_041831\ Resutls/xxx Results/xxx

# Save to csv file.
python3 -m Evaluation.EvalSeq --dir Results/MACVO_evaluate/06_06_054355/  --csv Results/MACVO_evaluate/06_06_054355/eval_euroc.csv

# Convert npy to txt
python3 Evaluation/convert_npy_to_txt.py --dir Results/MACVO_evaluate/06_06_054355/
```

- Visualization
MAC-VO defaults save estimated poses and visual map as `pose.npz` and `tensor_map.npz`
```bash
python3 vis_map.py --dir Results/MACVO_Mapping\@f4_taskdriven/06_13_163713/
```


### TSRB Benchmark with ROS Bags

Rosbags are read directly — no ROS node or image export needed.
Camera intrinsics are hardcoded from the TSRB RealSense D435i (640×480).

**Available sequences** (under `--bag_root/{seq}/*.bag`):
```
path1_1_ordered   path1_1_1_ordered   path1_2_ordered   path2_1_ordered
north_path_1_disordered   path1_1_disordered   path1_2_disordered   path1_3_disordered
```

**Output per sequence per round** (saved under `--result_dir/tsrb/mac_vo/Round{N}/`):
- `{seq}_AllFrameTrajectory.txt` — TUM format: `timestamp tx ty tz qx qy qz qw`
- `{seq}_latency.txt` — per-frame wall-clock time

#### 1. Start the Docker container

```bash
xhost +local:docker
docker run -u root --gpus all --runtime=nvidia -it --rm \
  -e DISPLAY=$DISPLAY \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v /home/yanwei/slam_ws/src/opensource/dp/MAC-VO:/home/macvo/workspace \
  -v /mnt/IVALAB/rosbags/tsrb/multi_run:/bags \
  -v /mnt/DATA/experiments:/mnt/DATA/experiments \
  macvo:latest
```


#### 2. Run the benchmark (inside container)

```bash
cd /home/macvo/workspace

# All sequences, 1 round (default config: MACVO_Fast.yaml)
python bench_rosbag.py \
  --odom Config/Experiment/MACVO/MACVO_TSRB_Bench.yaml \
  --bag_root /bags \
  --result_dir /mnt/DATA/experiments/mac_vo/

# Single sequence, 5 rounds
python bench_rosbag.py \
  --odom Config/Experiment/MACVO/MACVO_TSRB_Bench.yaml \
  --bag_root /bags \
  --seq path1_1_ordered \
  --num_rounds 5 \
  --result_dir /mnt/DATA/experiments/mac_vo/

# Downsample images (faster, less accurate)
python bench_rosbag.py \
  --odom Config/Experiment/MACVO/MACVO_TSRB_Bench.yaml \
  --bag_root /bags \
  --seq path1_1_ordered \
  --img_scale 0.5 --stride 2 \
  --result_dir /mnt/DATA/experiments/mac_vo/

# Force re-run even if trajectory file exists
python bench_rosbag.py \
  --odom Config/Experiment/MACVO/MACVO_TSRB_Bench.yaml \
  --bag_root /bags \
  --result_dir /mnt/DATA/experiments/mac_vo/ \
  --overwrite
```

Key flags:
| Flag | Default | Description |
|---|---|---|
| `--odom` | `Config/Experiment/MACVO/MACVO_Fast.yaml` | Odometry config YAML |
| `--bag_root` | `/mnt/IVALAB/rosbags/tsrb/multi_run` | Root dir with per-sequence bag subdirs |
| `--seq` | *(all)* | Run a single sequence by name |
| `--num_rounds` | 1 | How many times to repeat each sequence |
| `--stride` | 1 | Frame stride (2 = every other frame) |
| `--img_scale` | 1.0 | Downscale factor (0.5 → 320×240) |
| `--warmup` | 10 | Frames excluded from latency stats |
| `--overwrite` | false | Re-run even if output already exists |
| `--result_dir` | `/mnt/DATA/experiments/mac_vo/` | Where to save results |

#### 3. Live visualization (optional)

```bash
# On the host (or any machine on the network), start a Rerun viewer:
rerun

# Then launch the container with --network host so TCP is reachable:
xhost +local:docker
docker run -u root --gpus all --runtime=nvidia -it --rm \
  --network host \
  -e DISPLAY=$DISPLAY \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v /home/yanwei/slam_ws/src/opensource/dp/MAC-VO:/home/macvo/workspace \
  -v /mnt/IVALAB/rosbags/tsrb/multi_run:/bags \
  -v /mnt/DATA/experiments:/mnt/DATA/experiments \
  macvo:latest

# Inside the container, add --useRR (connects to 127.0.0.1:9876 by default):
python bench_rosbag.py \
  --odom Config/Experiment/MACVO/MACVO_TSRB_Bench.yaml \
  --bag_root /bags --seq path1_1_ordered \
  --useRR --result_dir /mnt/DATA/experiments/mac_vo/
```
