#!/bin/bash
set -e

mkdir -p build && cd build
mkdir -p ../release
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j$(nproc)
cp capture_box_demo ../release/