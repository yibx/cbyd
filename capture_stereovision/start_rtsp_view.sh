#!/bin/bash
#
# start_rtsp_view.sh — 一键拉取 ARM 端全部 RTSP 流并播放
#
# 用法:
#   ./start_rtsp_view.sh [ARM_IP] [cam_list]
#
# 例:
#   ./start_rtsp_view.sh                        # 默认 192.168.1.87, 全部 8 路
#   ./start_rtsp_view.sh 192.168.1.87           # 指定 IP, 全部 8 路
#   ./start_rtsp_view.sh 192.168.1.87 "0,4"     # 只播放 cam 0 和 cam 4
#

ARM_IP="${1:-192.168.1.87}"
CAM_LIST="${2:-0,1,2,3,4,5,6,7}"

RTSP_PORT=8554

# cam_id → video 路径名 (cam 4~7 对应 /dev/video11~14)
declare -A VIDEO_PATH=(
    [0]="video0"
    [1]="video1"
    [2]="video2"
    [3]="video3"
    [4]="video11"
    [5]="video12"
    [6]="video13"
    [7]="video14"
)

echo "=== RTSP 拉流播放 ==="
echo "ARM IP : $ARM_IP"
echo "Camera : $CAM_LIST"
echo ""

IFS=',' read -ra CAMS <<< "$CAM_LIST"

for cam in "${CAMS[@]}"; do
    cam=$(echo "$cam" | xargs)  # trim whitespace
    path="${VIDEO_PATH[$cam]}"
    url="rtsp://${ARM_IP}:${RTSP_PORT}/${path}"

    echo "[cam $cam] $url"
    ffplay -rtsp_transport tcp -fflags nobuffer -flags low_delay \
           -window_title "cam${cam} - ${path}" \
           -x 960 -y 540 \
           "$url" &
done

echo ""
echo "已启动 ${#CAMS[@]} 个 ffplay 窗口. 关闭: pkill ffplay"
echo ""

wait
