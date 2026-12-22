---
venue: ICRA
year: 2024
repo: robotperf__benchmarks
url: https://github.com/robotperf/benchmarks
commit: f448b22
paper: "RobotPerf: An Open-Source, Vendor-Agnostic, Benchmarking Suite for Evaluating Robotics Computing System Performance"
languages: Python (launch and analysis), C++
ros: ROS 2 Humble
upstream_docker: "none (only a .devcontainer without ROS)"
replication_files: Dockerfile, docker/run_demo.py, docker/check_paper.py, docker/entrypoint.sh, docker/get_image3.sh, docker/power_msgs/, docker/COLCON_IGNORE
base_image: ros:humble-perception
gpu_required: "no"
data: "downloaded: authors' rosbags perception/image (65 MB, GitHub, in the image) and perception/image3 (2.7 GB, their public Google Drive, only for a3)"
demo: "perception benchmarks a1, a2, a5 (and a3 in a second command) on the CPU, 5 repeats, grey-box (LTTng) and black-box (MonitorNode), plus a comparison of Fig. 2 and the Section IV-B control claim with the result files of the repository"
run_command: docker build -t robotperf:demo . && docker run --rm --shm-size=1g robotperf:demo
result: partial
result_detail: "4 of the 19 benchmarks of the paper's Table III were run (a1, a2, a3, a5). Grey-box and black-box give the authors' order a2 < a5 < a1 (a2/a1 0.26 and 0.39, a5/a1 0.73 and 0.83) at 30.2 fps. The demo prints FAIL: one of 15 grey-box runs recorded 43 of 68 images (criterion: 45); a3 > a1 holds grey-box (3.2x) but not black-box (0.96x). Fig. 2 and the 6.5x control claim agree with the published result files. Times are indicative only (shared host). Control, manipulation and power need packages that we did not find in public; localization needs Isaac ROS or other data."
fixes: "ros-acceleration/image_pipeline built from source (tracepoints missing in the Humble package); tracetools rebuilt with LTTng; bokeh 2.4.3; python3-tk; gazebo_msgs added; minimal power_msgs stand-in so that MonitorNode starts; workspace at the hard-coded /tmp/benchmark_ws; headless driver for bag playback, tracing and analysis"
image_size: 3.6 GB
build_minutes: 4
work_minutes: 65
date: "2026-12-22"
---

## Summary

Partial. RobotPerf is a set of ROS 2 packages that time common robotics graphs, with the results of many
platforms stored next to them. Four of its perception benchmarks (a1 rectify + resize, a2 rectify, a3 stereo
disparity, a5 resize) build and run on an ordinary CPU with the authors' rosbags, both ways the paper describes:
grey-box (LTTng tracepoints) and black-box (a monitor node).

- **What agrees:** the relative cost of the benchmarks (a2 < a5 < a1) in both methods, and the 30 fps throughput.
  The bars of Fig. 2 and the control claim of Section IV-B can be recomputed from the repository's result files.
- **What does not:** the demo's own criterion failed. One grey-box run of a1 recorded 43 of 68 images, and the limit
  set beforehand was 45. The extra check a3 > a1 failed in black-box mode.
- **What could not be run:** control and manipulation (c1-c5, d1-d6) and power need packages that we did not find in
  public. For c1 the test nodes are public, but the controller tracepoints (`robotcore_control:*`) that its
  analysis reads are not. Localization (b1-b3) needs Isaac ROS and an NVIDIA GPU, or a dataset not used here.
- **Absolute latencies are not claimed.** The computer was shared (load 3 to 18 during the runs) and the container was
  limited to 3 CPUs.

## Repository

- `benchmarks/<category>/<id>_<name>/`: a ROS 2 package with `benchmark.yaml` (all published results),
  `trace_*.launch.py` (grey-box), `trace_*_auto.launch.py` (`ros2_benchmark`, black or grey) and `analyze_*.launch.py`.
- `benchmarks/other/`: the tracepoint library, the trace analysis and the `ros2 benchmark` command.
- In `benchmark.yaml`, a latency `value` is normally the maximum (it equals the maximum in the `note` for 411 of the 417
  results that give one). The mean is only in the `note`.
- Code that lives elsewhere: `robotperf/ros2_benchmark`, `robotperf/ros2_tracing`, `robotperf/rosbags` and
  `ros-acceleration/image_pipeline` are public. `robotcore_control_ros2`, `robotcore_manipulation_moveit2`,
  `robotcore-power` and `power_msgs` were not found in public (search of GitHub, 2026-12-22). In issue 237 a maintainer
  says that `power_msgs` is proprietary and suggests to write one's own `Power.msg` or to leave power out. The later
  benchmarks d7 and d8, not in the paper, need `robotcore_manipulation_moveit2` and `cobra_setup`, also not found.

## Steps

1. **Reading.** Paper from arXiv (2309.09212v2), Figs. 2 and 3 read from the page images, and the open and closed
   issues. The results list no i7-11700KF. The nearest general-purpose CPU with many repeats is the i7-8700K.
2. **Pass criterion**, written before the first run and not changed:
   - C1: Fig. 2 bars equal the yaml values rounded to 1 ms, speed-ups within 2 %; i7-12700H faster than AGX Orin on c1,
     c3, c4, c5 and 6.5x slower on c2. I had already seen these values, so this is not a blind test.
   - C2: every grey-box run of a1, a2, a5 has at least 45 of 68 images complete and at most 10 % lost messages.
   - C3: median mean latency a2 < a5 < a1 in both modes; grey-box a2/a1 in 0.25-0.65 and a5/a1 in 0.6-1.0.
   - C4: black-box throughput within 5 % of 30 fps.
   - Extra for a3: median mean latency a3 > a1.
3. **Image** (at most 3 build jobs). First build failed on a colcon option of mine (`--allow-overriding`), removed.
   - The Humble `image_proc` has no `image_proc_resize_cb_init` tracepoint, which `analyze_a5_resize.launch.py`
     expects. The fork `ros-acceleration/image_pipeline` has it, so it is built from source.
   - `tracetools` is rebuilt with LTTng (`ros2 run tracetools status`: `Tracing enabled`).
4. **Smoke test, one repeat.** Grey-box worked at once. Black-box stopped with `package 'gazebo_msgs' not found`,
   because `DataLoaderNode` creates a publisher for every topic of the bag. Installing `ros-humble-gazebo-msgs` fixed it.
   `MonitorNode` also subscribes to a `power_msgs/msg/Power` topic, so a three-field stand-in message was added. No
   power is measured. Checked afterwards: without it `ros2_benchmark` still builds, but `MonitorNode` stops with
   `package 'power_msgs' not found` when the launch file asks for that message type.
5. **Main run**, 5 repeats, benchmarks interleaved, 18:48 to 19:05. Then a3 with a1, 3 repeats, 19:05 to 19:20.
   Between the smoke tests and the main run only the reference column of the summary table was corrected.

Every run was made with `--cpus=3` and without the GPU.

## Result

Main run:

```
| benchmark | type | median of mean latency (ms) | range | authors, i7-8700K (ms) |
| a1 | grey | 11.11 | 7.93-12.44 | 13.80 |
| a2 | grey | 2.87 | 2.34-3.15 | 7.40 |
| a5 | grey | 8.15 | 6.83-9.90 | 12.19 |
| a1 | black | 8.57 | 7.96-8.80 | 13.84 |
| a2 | black | 3.34 | 2.83-3.52 | 12.08 |
| a5 | black | 7.10 | 6.13-7.21 | 13.27 |
[demo] ok   C1 published numbers
[demo] FAIL C2 grey-box runs complete
[demo] ok   C4 black-box throughput 30 fps +-5 %
[demo] ok   C3 order a2 < a5 < a1 (grey: a2/a1 = 0.26, a5/a1 = 0.73)
[demo] ok   C3 order a2 < a5 < a1 (black: a2/a1 = 0.39, a5/a1 = 0.83)
[demo] RESULT: FAIL
```

a3 run: grey-box a3 27.25 ms (24.43-27.28) and a1 8.45 ms (8.12-8.92); black-box a3 7.39 ms (6.92-8.18) and
a1 7.73 ms (7.60-8.12). Authors' i7-8700K for a3: 24.50 ms grey-box, 21.85 ms black-box. The demo prints FAIL because
of the black-box order. One possible reason is that the grey-box run plays all 1301 image pairs and the black-box run
only 150 frames from the start of the bag. This was not checked.

Ratios next to the authors' desktop CPUs (medians of the mean latencies in `benchmark.yaml`):

| ratio | ours grey | i7-8700K grey | Ryzen 4650G grey | ours black | i7-8700K black | Ryzen 4650G black | i5-13600K black |
|---|---|---|---|---|---|---|---|
| a2/a1 | 0.26 | 0.54 | 0.35 | 0.39 | 0.87 | 0.41 | 0.31 |
| a5/a1 | 0.73 | 0.88 | 0.76 | 0.83 | 0.96 | 0.82 | 0.79 |

The order a2 < a5 < a1 is that of these three desktop CPUs, not of every platform in the results. For example, the
i7-12700H has a5/a1 = 1.07 (black-box, two runs each) and the Kria KR260 has 1.10 (grey-box).

**The failed criterion.** In grey-box run 1 of a1, the analysis found 43 complete images and no lost messages. The
component container crashed with a segmentation fault when it was stopped (`exit code -11`). It was the only one of the
21 grey-box runs of the two sessions with that crash, and the only one below 67 images. Were the last trace buffers
lost in the crash? Not confirmed.

**Published numbers recomputed from the result files** (`check_paper.py`; nothing is measured here):

| Paper | Paper value | `benchmark.yaml` |
|---|---|---|
| Fig. 2, a1, KR260 without / with accelerator | 222 / 67 ms, 3.3x | 222.34 / 66.82 ms, 3.33x |
| Fig. 2, a2 | 93 / 21 ms, 4.4x | 92.61 / 21.02 ms, 4.41x |
| Fig. 2, a5 | 173 / 15 ms, 11.5x | 173.20 / 15.31 ms, 11.31x |
| Sec. IV-B, c2, i7-12700H vs AGX Orin | 6.5x slower | 10.04 / 1.535 ms, 6.54x |
| Sec. IV-B, c1, c3, c4, c5 | i7-12700H faster | 0.37, 0.39, 0.56, 0.13 of the Orin latency |

Two remarks that help to read these numbers:

- They are maxima, not means. The caption of Fig. 3 says so ("the maximum across a series of runs"); the sentence on c2
  in Section IV-B and the caption of Fig. 2 do not repeat it. For c2 the notes give a mean of 0.21 ms (i7-12700H) and
  0.153 ms (AGX Orin), a ratio of 1.4 instead of 6.5.
- The KR260 bars in Fig. 2 are the lowest of several stored runs: a1 has 17 between 222 and 333 ms, a2 has 93 and
  203 ms, a5 has 173 and 375 ms. The 11.5x appears to be 173/15 with rounded values; the unrounded ratio is 11.3x.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/robotperf__benchmarks.git
cd robotperf__benchmarks
docker build -t robotperf:demo .
docker run --rm --shm-size=1g robotperf:demo                                          # a1, a2, a5; about 17 min
docker run --rm robotperf:demo python3 /opt/demo/check_paper.py                       # published numbers only
docker/get_image3.sh <data>                                                           # 2.7 GB, for a3; absolute path
docker run --rm --shm-size=1g -v <data>:/tmp/benchmark_ws/src/rosbags/perception/image3:ro \
  robotperf:demo python3 /opt/demo/run_demo.py --benchmarks a3 a1 --repeats 3
```

`get_image3.sh` was tested on 2026-12-22: it resumes an interrupted download, and the files are identical to those of
the a3 run. `docker/COLCON_IGNORE` keeps the stand-in `power_msgs` out of a user's own colcon workspace.

Add `-v <output>:/out -e OUTPUT_DIR=/out` to keep the logs of every run.

## Limitations / notes

- The times are indicative only. The i7-8700K values are medians over the authors' manual and automatic runs, on a
  different CPU and an unknown load.
- a4 was not run: its rosbag is 9.1 GB. Its package is not built in this image.
- b1 has a stella_vslam launch file for the CPU, but it needs the r2b dataset and `stella_vslam_ros`, and the
  repository stores no CPU-only result to compare with. It was not tried.
- Middleware (n1-n8) and meta (m1-m7) benchmarks are not part of the paper's list and were not run.
- Fig. 3 (radar plots) was not redrawn.

## Reviewer note (2026-12-22)

- The run lines of the main run and the a3 run give the medians and ratios of the tables; the criterion (18:37) is older than the first run. The remark on c2 was checked in `benchmark.yaml`: maximum 10.04 ms (i7-12700H) against 1.53 ms (AGX Orin), means 0.21 and 0.15 ms.
- `partial`: 4 of 19 benchmarks, on a shared host and another CPU. What is shown is that the published packages work with some repairs and rank three perception tasks as in the authors' results. The latencies themselves are not a replication.
- C1 only recomputes figures from the authors' stored results. It confirms that the paper and the repository agree, not that the measurements can be repeated.
- The FAIL of C2 comes from one run with 43 images instead of 45; it was kept.
