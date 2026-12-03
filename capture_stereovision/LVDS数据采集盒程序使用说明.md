# LVDS数据采集盒程序使用说明

## 一、demo 程序编译

### 程序编译

```bash
$ cd capture_box_demo
$ ./build.sh
```

### 运行

```bash
$ cd release
$ ./capture_box_demo <server_ip>

# 例:
$ ./capture_box_demo 192.168.10.87
```

## 二、命令说明

| 命令          | 说明                                            |
| :------------ | :---------------------------------------------- |
| `c0 <config>` | 配置解串器通道 0 (cam0~3)                       |
| `c1 <config>` | 配置解串器通道 1 (cam4~7)                       |
| `s`           | 通知 ARM 开启采集管线 (创建所有数据通道)        |
| `fps <n>`     | 设置抽帧帧率，仅允许 1/2/3/5/6/10/15/30         |
| `start`       | 开始接收视频流 (仅终端打印，不存图)             |
| `start N`     | 取图模式：接收 N 帧，每帧存为独立 `.raw` 文件   |
| `stop`        | 停止推流 (数据通道保持连接，可重新 start)       |
| `rst`         | 热重启 ARM 端 (销毁所有数据通道 + 重连控制通道) |
| `q`           | 退出程序                                        |

## 三、RTSP 拉流显示

```bash
$ ./capture_box_demo 192.168.10.87       #运行 demo
$ c0 alg_ox08b_1_ch_96717_slave.json    # 配置解串器 0
$ c1 alg_ox08b_1_ch_96717_slave.json    # 配置解串器 1
$ s                                     # 开启采集管线
```

ARM 端通过 mediamtx (端口 8554) 提供 RTSP 服务，采集管线启动后自动推流。

### 安装  ffmpeg

```bash
$ sudo apt install ffmpeg
```

### RTSP URL 规则

| cam_id | RTSP URL | 说明 |
|--------|----------|------|
| 0 | `rtsp://<ip>:8554/video0` | 解串器 0, 相机 0 |
| 1 | `rtsp://<ip>:8554/video1` | 解串器 0, 相机 1 |
| 11 | `rtsp://<ip>:8554/video11` | 解串器 1, 相机 0 |
| 12 | `rtsp://<ip>:8554/video12` | 解串器 1, 相机 1 |

路径名与设备名 `/dev/video<N>` 一一对应。

### 拉流播放

```bash
# 全部端口 (ARM IP: 192.168.1.87)
ffplay rtsp://192.168.10.87:8554/video0  # 解串器0, 相机0
ffplay rtsp://192.168.10.87:8554/video1  # 解串器0, 相机1
ffplay rtsp://192.168.10.87:8554/video2  # 解串器0, 相机2
ffplay rtsp://192.168.10.87:8554/video3  # 解串器0, 相机3
ffplay rtsp://192.168.10.87:8554/video11  # 解串器1, 相机0
ffplay rtsp://192.168.10.87:8554/video12  # 解串器1, 相机1
ffplay rtsp://192.168.10.87:8554/video13  # 解串器1, 相机2
ffplay rtsp://192.168.10.87:8554/video14  # 解串器1, 相机3

# 一键启动所有活跃通道 (用脚本)
$ ./start_rtsp_view.sh 192.168.10.87
```

## 四、SRT 工作流

```bash
$ ./capture_box_demo 192.168.10.87       #运行 demo
$ c0 alg_ox08b_1_ch_96717_slave.json    # 配置解串器 0
$ c1 alg_ox08b_1_ch_96717_slave.json    # 配置解串器 1
$ s                                     # 开启采集管线
$ fps 2                                  # 设置抽帧 2fps
$ start 10                               # 收 10 帧图像，存为 .raw 文件
$ start                                  # 切换为视频流模式，只打印不存图
$ stop                                   # 停止推流
```

### ARM 端配置文件路径

`c0`/`c1` 命令指定的 JSON 配置文件名，实际读取路径在 ARM 板上：

``` bash
/opt/aili/config/
├── sensor/
│  ├── alg_ox08b_1_ch_96717_master.json
│  ├── alg_ox08b_1_ch_96717_slave.json
│  ├── alg_isx_031_1_ch_master.json
│  ├── alg_isx_031_1_ch_slave.json
│  ├── alg_isx_031_2_ch_master.json
│  ├── alg_isx_031_2_ch_slave.json
│  └── table/           # 传感器初始化寄存器表
└── trigger/
  └── trigger_cfg.json
```

### 切换相机

```bash
$ rst                                    # 热重启 ARM ,便可重新配置解串器
```

