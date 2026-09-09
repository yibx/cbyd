# capture_box_demo 使用说明

LVDS 采集盒 SRT 远程客户端。通过控制通道 (port 31000) 下发命令，数据通道 (port 31001+cam_id) 接收图像帧。

## 目录说明

- `src/`              源代码
  - `main.cpp`        主程序 (命令交互 + 帧接收)
  - `srt_controller.*` 控制通道 (port 31000)
  - `srt_receiver.*`   数据通道 (port 31001+, 每通道一个线程)
- `include/`           本地头文件
- `3rdparty/`          第三方库 (libsrt)
- `CMakeLists.txt`     cmake 编译文件
- `build.sh`           一键编译脚本
- `release/`           编译产物输出目录

## 编译

```bash
$ cd capture_box_demo
$ ./build.sh
```

产物: `release/capture_box_demo`

> 依赖: CMake 3.14+, C++17, libsrt, pthread

## 使用说明

### 运行

```bash
$ cd release
$ ./capture_box_demo <server_ip>

# 例:
$ ./capture_box_demo 192.168.1.100
```

### 命令

| 命令 | 说明 |
|------|------|
| `stat` | 查询 ARM 状态 (通道数、推流状态) |
| `c0 <config>` | 配置解串器通道 0 (cam0~3) |
| `c1 <config>` | 配置解串器通道 1 (cam4~7) |
| `s` | 通知 ARM 开启采集管线 (创建所有数据通道) |
| `fps <n>` | 设置抽帧帧率，仅允许 1/2/3/5/6/10/15/30，非法值回退到 5 |
| `start` | 开始接收视频流 (仅终端打印，不存图) |
| `start N` | 取图模式：接收 N 帧，每帧存为独立 `.raw` 文件 |
| `stop` | 停止推流 (数据通道保持连接，可重新 start) |
| `rst` | 热重启 ARM 端 (销毁所有数据通道 + 重连控制通道) |
| `q` | 退出程序 |

### 数据通道端口映射

通道用实际 cam_id 编号，port = 31001 + cam_id:

| 传感器 | cam_id | port | 分辨率 |
|--------|--------|------|--------|
| OX08B (1ch) | 0, 4 | 31001, 31005 | 3840×2160 |
| ISX031 (2ch) | 0, 1, 4, 5 | 31001, 31002, 31005, 31006 | 1920×1536 |

最多支持 8 通道 (cam_id 0~7)。

### 典型工作流

```
$ ./capture_box_demo 192.168.1.100

> c0 alg_ox08b_1_ch_96717_slave.json    # 配置解串器 0
> c1 alg_ox08b_1_ch_96717_slave.json    # 配置解串器 1
> s                                      # 开启采集管线
> fps 5                                  # 设置抽帧 5fps
> start 10                               # 收 10 帧图像，存为 .raw 文件
> start                                  # 切换为视频流模式，只打印不存图
> stop                                   # 停止推流
> rst                                    # 热重启 ARM
> q                                      # 退出
```

### 接收文件说明

- `start` 不带参数: 终端打印每帧信息，**不写盘**
- `start N`: 每帧存到 `../uyvy/` 目录 (自动创建)

文件命名: `<timestamp>_<port>_<W>x<H>.raw`

> 例: `1784306186921123456_31001_3840x2160.raw`
