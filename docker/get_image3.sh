#!/bin/bash
# Fetch the rosbag perception/image3 (2.7 GB) used by benchmark a3 from the authors' public Drive folder
# (link in https://github.com/robotperf/rosbags). Usage: docker/get_image3.sh <output folder>
set -e
out=${1:?usage: get_image3.sh <output folder>}
mkdir -p "$out"
base="https://drive.usercontent.google.com/download?export=download&confirm=t&id="
curl -fL -o "$out/metadata.yaml" "${base}1icGbusk_Zvh8ydq2W_73d1bG59c4cm_M"
curl -fL -C - -o "$out/rosbag2_2023_03_15-18_46_42_0.db3" "${base}1wPmyFcKx4OcrwLMOHjt5XUiDQk7Mlnnn"
