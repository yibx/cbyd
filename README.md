## ntp校时

### rk3588开发版
```bash
# 设置时区
sudo timedatectl set-timezone Asia/Shanghai
timedatectl
# 设置systemd-timesyncd配置
sudo vim /etc/systemd/timesyncd.conf
sudo systemctl restart systemd-timesyncd
sudo timedatectl set-ntp true
# 查看日志
journalctl -u systemd-timesyncd -f
# 验证是否连通
nc -zv 192.168.1.100 123 -u
```

```bash
#timesyncd.conf
[Time]
NTP=192.168.1.102
#FallbackNTP=ntp.ubuntu.com
#RootDistanceMaxSec=5
PollIntervalMinSec=16
PollIntervalMaxSec=128
#ConnectionRetrySec=30
#SaveIntervalSec=60
```


### 麒麟服务器

```bash
# 开启端口
sudo ufw allow proto udp from 192.168.1.0/24 to any port 123
# 修改配置
sudo vim /etc/chrony/chrony.conf
systemctl restart chronyd
# 查看状态
chronyc tracking
chronyc clients
sudo tcpdump -nn udp port 123
```

```bash
# Welcome to the chrony configuration file. See chrony.conf(5) for more
# information about usuable directives.

# This will use (up to):
# - 4 sources from ntp.ubuntu.com which some are ipv6 enabled
# - 2 sources from 2.ubuntu.pool.ntp.org which is ipv6 enabled as well
# - 1 source from [01].ubuntu.pool.ntp.org each (ipv4 only atm)
# This means by default, up to 6 dual-stack and up to 2 additional IPv4-only
# sources will be used.
# At the same time it retains some protection against one of the entries being
# down (compare to just using one of the lines). See (LP: #1754358) for the
# discussion.
#
# About using servers from the NTP Pool Project in general see (LP: #104525).
# Approved by Ubuntu Technical Board on 2011-02-08.
# See http://www.pool.ntp.org/join.html for more information.
#pool cn.pool.ntp.org iburst maxsources 4
#pool 0.cn.pool.ntp.org iburst maxsources 1
#pool 1.cn.pool.ntp.org iburst maxsources 1
#pool 2.cn.pool.ntp.org iburst maxsources 2
#include /etc/chrony/chrony.conf.d/*.conf
#
local stratum 8

allow 192.168.1.0/24

# This directive specify the location of the file containing ID/key pairs for
# NTP authentication.
keyfile /etc/chrony/chrony.keys

# This directive specify the file into which chronyd will store the rate
# information.
driftfile /var/lib/chrony/chrony.drift

# Uncomment the following line to turn logging on.
#log tracking measurements statistics

# Log files location.
logdir /var/log/chrony

# Stop bad estimates upsetting machine clock.
maxupdateskew 100.0

# This directive enables kernel synchronisation (every 11 minutes) of the
# real-time clock. Note that it can’t be used along with the 'rtcfile' directive.
rtcsync

# Step the system clock instead of slewing it if the adjustment is larger than
# one second, but only in the first three clock updates.
makestep 1 3

```

## 源码编译

### 依赖库安装

flann 库比阿姨报错处理：

报错：

CMake Error at /src/cpp/CMakeLists.txt:33 (add_library):
    No SOURCES given to target: flann_cpp

CMake Error at /src/cpp/CMakeLists.txt:91 (add_library):
    No SOURCES given to target: flann

解决方案：

cd flann
touch src/cpp/empty.cpp

gedit src/cpp/CMakeLists.txt

33行修改
add_library(flann_cpp SHARED " ")
add_library(flann_cpp SHARED empty.cpp)

91行修改
add_library(flann SHARED " ")
add_library(flann SHARED empty.cpp)

清空build文件夹再次编译


### yaml-cpp

mkdir build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release -DYAML_BUILD_SHARED_LIBS=ON
make -j4

### libhv

./configure --with-mqtt --with-openssl && make clean && make -j4

存在bug

如果链接mqtt失败，tcp一直处在CLOSED状态，导致 too many files的问题

修复1：创建 socket 时添加 SO_LINGER 强制释放
修改 mqtt_client_connect 函数末尾：
```c
#include <sys/socket.h>
int mqtt_client_connect(mqtt_client_t* cli, const char* host, int port, int ssl) {
    if (!cli) return -1;
    hv_strncpy(cli->host, host, sizeof(cli->host));
    cli->port = port;
    cli->ssl = ssl;
    hio_t* io = hio_create_socket(cli->loop, host, port, HIO_TYPE_TCP, HIO_CLIENT_SIDE);
    if (io == NULL) return ERR_SOCKET;

    // ==========新增SO_LINGER配置==========
    int fd = hio_fd(io);
    struct linger ling;
    ling.l_onoff = 1;
    ling.l_linger = 2; // 2秒内未完成挥手，内核强制销毁socket
    setsockopt(fd, SOL_SOCKET, SO_LINGER, &ling, sizeof(ling));
    // ====================================

    if (ssl) {
        if (cli->ssl_ctx) {
            hio_set_ssl_ctx(io, cli->ssl_ctx);
        }
        hio_enable_ssl(io);
    }
    cli->io = io;
    hevent_set_userdata(io, cli);
    hio_setcb_connect(io, on_connect);
    hio_setcb_close(io, on_close);
    if (cli->connect_timeout > 0) {
        cli->timer = htimer_add(cli->loop, connect_timeout_cb, cli->connect_timeout, 1);
        hevent_set_userdata(cli->timer, cli);
    }
    return hio_connect(io);
}
```
修复 2：mqtt_client_free 释放残留 io
```c
void mqtt_client_free(mqtt_client_t* cli) {
    if (!cli) return;
    // 新增：关闭残留socket
    if (cli->io) {
        hio_close(cli->io);
        cli->io = NULL;
    }
    if (cli->timer) {
        htimer_del(cli->timer);
        cli->timer = NULL;
    }
    hmutex_destroy(&cli->mutex_);
    if (cli->ssl_ctx && cli->alloced_ssl_ctx) {
        hssl_ctx_free(cli->ssl_ctx);
        cli->ssl_ctx = NULL;
    }
    HV_FREE(cli->reconn_setting);
    HV_FREE(cli->will);
    HV_FREE(cli);
}
```
修复 3：mqtt_client_disconnect 等待发送完成再 close（异步优化）

若需要彻底解决时序问题，可将 hio_close 挪到 write 完成回调，临时缓解可调整顺序，优先保证 DISCONNECT 发出。

修复 4：可选：添加 TCP Keepalive（减少异常断连频次）
在 SO_LINGER 代码下方追加：
```c
int keepalive = 1;
setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &keepalive, sizeof(int));
int ka_idle = 60;
int ka_intv = 10;
int ka_cnt = 3;
setsockopt(fd, IPPROTO_TCP, TCP_KEEPIDLE, &ka_idle, sizeof(int));
setsockopt(fd, IPPROTO_TCP, TCP_KEEPINTVL, &ka_intv, sizeof(int));
setsockopt(fd, IPPROTO_TCP, TCP_KEEPCNT, &ka_cnt, sizeof(int));
```
使用 ss -s 观测到 closed 持续上涨的直接元凶：创建 socket 无SO_LINGER、关闭仅close不shutdown，Broker 无法完成四次挥手，socket 永久滞留内核；  
上层 C++ 代码无论怎么优化线程、析构、重连逻辑，都绕不开本文件底层 socket 生命周期缺陷；  
做完上面两处核心修复，重新编译 libhv，再编译你的业务程序，ss -s中 closed 数值将不再单向持续上涨。  

### srt编译
```bash
mkdir build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=./install
make -j4
```

### openssl
```
./config
make -j4
make install
```
### cbyd

1、代码结构

-include
--common_base.h    
--data_outputter.h  
--industrial_mqtt_client.h  
--lock_free_queue.h  
--LSSDK                   
--point_cloud_fuser.h   
--system_state_manager.h
--config_loader.h  
--easylogging++.h   
--lidar_bg_diff.h           
--Logger.h           
--point_cloud_acquirer.h  
--six_dof_calculator.h  
--wharf_dock_checker.h

-src
--config_loader.cpp   
--easylogging++.cc            
--lidar_bg_diff.cpp  
--main.cpp                  
--point_cloud_fuser.cpp   
--system_state_manager.cpp
--data_outputter.cpp  
--industrial_mqtt_client.cpp  
--Logger.cpp         
--point_cloud_acquirer.cpp  
--six_dof_calculator.cpp  
--wharf_dock_checker.cpp

2、编译

mkdir build && cd build
cmake ..
make -j8


## LidarBgDiff 船舶背景差分监测模块全参数说明和调参指南

### 一、YAML 全局算法参数总览
```yaml
# 背景差分邻域距离阈值（米）
dist_threshold: 0.15
# 欧式聚类邻域半径（米）
cluster_eps: 0.3
# 船舶最小有效聚类点数
cluster_min_points: 20
# 判定停稳需要连续稳定帧数
stable_frame_count: 12
# 船舶中心位移阈值（米），小于该值判定静止
stable_dist_threshold: 0.5
# 船舶最小有效点云总数，低于则认为无船
min_valid_ship_points: 150
```
### 二、参数含义、影响、调整方案

1. dist_threshold 背景差分距离阈值（m）
含义
背景点云构建 KDTree，对当前帧每个降采样点搜索最近背景点；
两点空间距离大于该阈值则判定为前景（船舶），小于则判定为码头静态背景直接剔除。
内部提前计算距离平方对比，无 sqrt 开销。
配套体素降采样固定 0.02m。
业务影响
值过小：大量船体点被误判为背景，船体残缺、识别不到船；
值过大：码头栏杆、浮标、墙体噪点全部保留，前景混入大量静态干扰，聚类后出现虚假船舶。
调参策略
近距毫米波 / 激光雷达（0.01~0.03m 精度）：0.10 ~ 0.18
远距离码头雷达、远距离扫描：0.20 ~ 0.30
雨天 / 雾天噪点多：适当加大；船体与码头间隙极小（贴岸停靠）：适当缩小。

2. cluster_eps 欧式聚类半径（m）
含义
前景点云做欧式连通聚类：两点间距小于该值视为同一物体；
算法只保留最大一簇作为船舶，其余小簇全部滤除。
业务影响
过小：船体被拆分成多个小簇，最大簇仅一小块船体，包围盒失真；
过大：远处浮漂、岸边杂物与船体粘连合并，包围盒偏大、中心偏移。
调参策略
小型作业船、近距离雷达：0.2 ~ 0.3；
大型货船、远距离雷达点云稀疏：0.35 ~ 0.6；
水面漂浮杂物多：适当减小，分离船体与漂浮噪点。

3. cluster_min_points 单簇最小点数
含义
欧式聚类时，点数少于该值的簇直接丢弃，过滤微小噪点簇。
业务影响
数值太大：远处小船、船体局部点云稀疏时直接被过滤，识别丢失；
数值太小：水花、水面噪点形成微小簇，产生虚假船舶。
调参策略
近距离高密度点云：15 ~ 30；
远距离稀疏点云：8 ~ 15；
水面浪花、水花严重场景适当加大。

4. min_valid_ship_points 船舶全局最小有效点数
含义
聚类输出完整船体点云总点数，低于该值直接判定 SHIP_LEAVE 无船舶。
业务影响
数值偏大：远处刚驶入泊位的船舶点数不足，延迟检测；
数值偏小：残留噪点小簇误判为船舶，持续输出虚假船位。
调参策略
雷达近距离覆盖泊位：120 ~ 200；
远距离、斜向扫描点云稀疏：60 ~ 120。

5. stable_frame_count 停稳判定连续帧数
含义
滑动窗口记录船舶中心坐标，只有历史缓存帧数达到该数值，才会计算位移判断是否静止；
窗口超出长度自动丢弃最早帧。
业务影响
数值大：停稳判定延迟，船舶停稳后需要多等若干帧才输出稳定状态；抗抖动更强；
数值小：极易受雷达点云抖动、水面波动干扰，频繁在「移动 / 稳定」来回跳变。
调参策略
对停稳实时性要求高：6 ~ 10；
港口风浪大、点云抖动剧烈：12 ~ 20。

6. stable_dist_threshold 船舶中心位移阈值（m）
含义
滑动窗口内当前帧船舶中心与窗口第一帧中心三维欧式距离；
距离小于该阈值判定 SHIP_STABLE 船舶停稳，否则持续移动。
业务影响
阈值大：轻微晃动、水流漂移不会判定移动，容易把缓慢漂移的船误判为停稳；
阈值小：微小点云抖动就判定船舶移动，稳定状态频繁跳变。
调参策略
要求严格判定船舶完全停靠锁死：0.2 ~ 0.4；
允许微小水流漂移、对稳定宽容度高：0.5 ~ 0.8。

### 三、内部固定硬编码参数（无 yaml 配置，如需修改改源码）

VOXEL_RES = 0.02f 体素降采样分辨率 (m)
作用：背景差分前对点云统一降采样，减少 KDTree 遍历耗时，提升实时性。
场景点云密集、算力充足：缩小至 0.01；
点云稀疏、追求低延迟：放大至 0.03~0.05。

### 四、完整执行链路 + 参数联动逻辑

原始点云 → 体素降采样 (VOXEL_RES)
背景 KDTree 差分，使用 dist_threshold 分割前景 / 背景
前景点云欧式聚类：cluster_eps 连通半径 + cluster_min_points 过滤小簇，保留最大船体
船体总点数校验：低于 min_valid_ship_points → 直接判定船舶离开
船体包围盒中心存入滑动历史队列
队列帧数达到 stable_frame_count 才计算位移
中心位移小于 stable_dist_threshold → 船舶停稳，否则移动

### 五、分场景成套推荐参数

场景 1：近距离激光雷达，泊位内船体点云密集，风浪小
```yaml
dist_threshold: 0.12
cluster_eps: 0.25
cluster_min_points: 15
stable_frame_count: 10
stable_dist_threshold: 0.3
min_valid_ship_points: 120
```

场景 2：远距离岸基雷达，点云稀疏，水面浪花多（当前默认方案）
```yaml
dist_threshold: 0.15
cluster_eps: 0.3
cluster_min_points: 20
stable_frame_count: 12
stable_dist_threshold: 0.5
min_valid_ship_points: 150
```

场景 3：风浪大、水面持续波动，抗抖动优先
```yaml
dist_threshold: 0.18
cluster_eps: 0.35
cluster_min_points: 25
stable_frame_count: 18
stable_dist_threshold: 0.6
min_valid_ship_points: 180
```

### 六、故障排查调参速查

检测不到船舶、船体残缺
增大 dist_threshold；减小 cluster_min_points；减小 min_valid_ship_points
大量虚假船舶、噪点被识别成船
减小 dist_threshold；增大 cluster_min_points、min_valid_ship_points
船舶明明停稳，状态持续显示移动
增大 stable_dist_threshold；适当增大 stable_frame_count
船舶轻微漂移就判定停稳
缩小 stable_dist_threshold
状态切换延迟很高，船停稳很久才输出稳定
减小 stable_frame_count

## 船舶点云 NDT 粗配准 + GICP 精配准 YAML 参数完整说明

适用场景：岸基雷达 / 双目相机采集船舶模型点云、船载多传感器点云融合、船模水池 6DoF 定位、双雷达点云拼接；NDT 粗匹配消除大位移 / 大角度偏差，GICP 精细收敛得到毫米级位姿。

一、NDT 粗配准模块（ndt）
作用：对点云分体素正态分布建模，鲁棒性强，适合初始位姿偏差大、点云残缺、海面噪点多、远距离船舶点云，输出粗略变换矩阵给 GICP 做初值。
```yaml
ndt:
  voxel:
    x: 0.1
    y: 0.1
    z: 0.1
  max_iter: 30
  trans_eps: 1e-6
  step_size: 0.1
  resolution: 0.5
  fit_thresh: 1.5
```
1. voxel x/y/z：NDT 体素网格尺寸，单位 m
当前值：0.1m 立方体网格
作用：把点云切分成三维格子，每个格子统计点云均值、协方差构建正态分布；网格越大抗噪越强、速度越快，精度下降；网格越小细节匹配越好，易受海面浪花、杂点干扰。
修改规则 & 场景：
1）远距离船舶、海面噪点多、点云稀疏 → 调大至 0.15~0.2m，抑制浪花噪点；
2）近距离船模、船体轮廓清晰、噪点少 → 缩小至 0.05~0.08m，提升粗匹配精度；
3）网格过大（>0.25）：船体细节丢失，容易匹配错位；过小（<0.05）：杂点造成匹配发散。

2. max_iter：NDT 迭代最大次数
当前 30 次。
作用：迭代优化刚体变换，达到收敛条件提前退出，否则跑完最大次数停止。
修改：
船舶初始偏差极大（多雷达跨帧、船舶大幅摆动）→ 加大到 40~50；
RTK 提供精准初值、偏差很小 → 减小至 15~20，提速；
数值过高增加耗时，过低容易没收敛就终止，粗匹配失效。

3. trans_eps：平移收敛阈值 1e-6 m
作用：连续两次迭代平移变化量小于该值，判定平移收敛，停止迭代。
船舶场景不用频繁修改：1e-6~1e-5 区间通用；放宽到 1e-4 可提速，但粗匹配精度下降。

4. step_size：线搜索步长
当前 0.1
作用：每次迭代沿下降方向的更新步长，控制收敛速度。
修改：
船舶大位移场景调大 0.15~0.2，快速跳出局部最优；
船体精细轮廓、初值较好调小 0.05，收敛更平稳。

5. resolution：NDT 分辨率（核心滤波阈值）0.5m
作用：过滤距离超过该值的对应点对，剔除跨船体、海面无关匹配点。
场景修改：
大船、远距离点云 → 增大 0.6~0.8；
小型船模、近距离双目点云 → 缩小 0.3~0.4；
数值过大容易把海面噪点和船体匹配，过小丢失有效对应点。

6. fit_thresh：匹配代价阈值 1.5
作用：迭代代价函数低于阈值判定匹配有效，高于则认为配准失败。
修改：
海面浪花多、点云残缺 → 提高至 2.0~2.5，容忍更高匹配误差；
干净船模点云、无杂点 → 降低至 1.0，过滤劣质匹配结果；
阈值过高会保留错误错位变换，过低容易直接判定匹配失败。

二、GICP 精配准模块（gicp）

作用：基于广义迭代最近点，同时约束点云法向 + 距离，收敛精度远高于 NDT；接收 NDT 粗变换初值，输出高精度 6DoF 位姿，适合船体轮廓精细对齐、毫米级定位、多帧点云融合。
```yaml
gicp:
  voxel:
    x: 0.05
    y: 0.05
    z: 0.05
  use_reciprocal: true
  max_corr_dist: 0.3
  max_iter: 150
  trans_eps: 1e-6
  euclid_eps: 1e-6
  rot_eps: 1e-3
  rand_num: 15
  fit_thresh: 1.0
  score_radius: 0.5
```
1. voxel x/y/z：GICP 下采样体素 0.05m
作用：精匹配前对点云降采样，平衡精度与计算耗时，比 NDT 体素更小，保留船体细节（甲板、舷边、船首轮廓）。
修改场景：
1）实时嵌入式（Jetson Orin）、多船并行配准 → 放大至 0.08~0.1m，降低计算量；
2）离线高精度船模重建、标定场景 → 缩小至 0.02~0.03m，极致精度；
注意：不可大于 NDT 体素，否则细节丢失，精匹配无法修正粗匹配误差。

2. use_reciprocal: true 互斥匹配开关
作用：开启双向对应点查找（源点找目标 + 目标反向找源点），大幅减少海面杂点、船体不对称结构造成的错误匹配对；船舶场景建议永远 true。
仅当点云完全单面缺失、严重遮挡时临时关闭 false，一般不修改。

3. max_corr_dist：最大匹配点对距离阈值 0.3m
作用：两点距离超过该值则舍弃，剔除船体与海面、远距离无关点匹配。
场景修改：
大型船舶、甲板跨度大 → 0.4~0.5m；
小型船模、近距离双目点云 → 0.15~0.2m；
数值过大容易引入浪花噪点，过小船体边缘点丢失，匹配漂移。

4. max_iter：精配准最大迭代次数 150
GICP 收敛慢于 NDT，默认给较高迭代上限。
修改：
初值精准（NDT 匹配效果好 + RTK 辅助）→ 80~100，提速；
船体曲面复杂、遮挡严重、点云噪声大 → 200~300，保证充分收敛；
嵌入式实时场景严格压低迭代次数，避免帧率下跌。

5. trans_eps /euclid_eps：平移收敛阈值 1e-6 m
trans_eps：变换平移增量阈值；euclid_eps：点对欧氏距离收敛阈值。
双阈值联合判定平移收敛，船舶高精度定位场景保持 1e-6 不变；
纯可视化、低精度跟踪场景可放宽至 1e-4，减少迭代耗时。

6. rot_eps：旋转收敛阈值 1e-3 rad
作用：旋转角增量小于该值判定角度收敛。
高精度姿态测量（船舶俯仰横滚监测）保持 1e-3；
仅平移定位、不关注角度可放宽至 5e-3。

7. rand_num：随机采样点数 15
作用：每次迭代随机抽取 N 个点计算匹配代价，加速求解。
嵌入式算力弱 → 减小至 8~10；
离线高精度标定 → 增大至 20~30，匹配稳定性提升。

8. fit_thresh：精匹配代价阈值 1.0
低于阈值代表匹配成功，高于判定匹配发散。
海面杂点多、船体遮挡：提高 1.2~1.5；
干净实验室船模点云：降低 0.6~0.8，过滤低质量收敛结果。

9. score_radius：协方差计算邻域半径 0.5m
作用：在该半径内搜索邻域点计算点云法向、协方差矩阵，是 GICP 核心参数，决定曲面约束效果。
修改：
船体大面积平整甲板 → 放大 0.6~0.7，法向更稳定；
船首、栏杆、细小曲面结构 → 缩小 0.3~0.4，捕捉局部曲率；
半径过大平滑掉船体棱角，过小法向受单点噪点剧烈波动。

三、分场景成套调参方案（直接复制使用）
场景 1：水池小型船模、双目近距离采集、低噪、离线高精度标定
```yaml
# NDT粗配准
ndt:
  voxel: {x:0.05,y:0.05,z:0.05}
  max_iter: 40
  trans_eps: 1e-6
  step_size: 0.08
  resolution: 0.3
  fit_thresh: 2.0
# GICP精配准
gicp:
  voxel: {x:0.02,y:0.02,z:0.02}
  use_reciprocal: true
  max_corr_dist: 0.2
  max_iter: 250
  trans_eps: 1e-6
  euclid_eps: 1e-6
  rot_eps: 5e-4
  rand_num: 25
  fit_thresh: 0.7
  score_radius: 0.3
```
场景 2：岸基雷达远距离船舶、海面浪花噪点大、实时 Jetson 嵌入式运行
```yaml
# NDT粗配准（抗噪优先）
ndt:
  voxel: {x:0.18,y:0.18,z:0.18}
  max_iter: 20
  trans_eps: 1e-5
  step_size: 0.15
  resolution: 0.7
  fit_thresh: 2.5
# GICP精配准（轻量化提速）
gicp:
  voxel: {x:0.08,y:0.08,z:0.08}
  use_reciprocal: true
  max_corr_dist: 0.45
  max_iter: 80
  trans_eps: 1e-5
  euclid_eps: 1e-5
  rot_eps: 3e-3
  rand_num: 8
  fit_thresh: 1.4
  score_radius: 0.6
```
场景 3：双雷达跨帧融合、船舶大幅摆动、初始位姿偏差大
```yaml
ndt:
  voxel: {x:0.12,y:0.12,z:0.12}
  max_iter: 50
  step_size: 0.2
  resolution: 0.6
  fit_thresh: 2.2
gicp:
  max_corr_dist: 0.4
  max_iter: 200
  score_radius: 0.55
```

## 雷达标定

- 坐标系：**X 沿码头向右，Y 垂直码头指向海里（朝向船），Z 竖直向上**；俯视（看向 Z+）右手定则：绕 Z 正角度 = 逆时针，负角度 = 顺时针。
- 图里：竖线是码头岸线；船停靠在岸线靠海一侧（Y>0）；雷达 A 在右下、雷达 B 在右上，两个雷达都在岸线后方陆侧（Y<0），雷达的箭头是雷达向前、扫向海面/船舶。

1、先看两个雷达朝向
雷达自身 X 轴 = 雷达箭头指向（扫描主方向，朝向船）：
- **雷达 A（右下）**：箭头朝左上（指向海面、船）。
  在这个俯视里：从 `+X`（向右）往 `+Y`（向海里）逆时针转，对应 `rotate_z > 0`（正值）。和你给的 `rz = 0.871803 rad` 符号一致。
- **雷达 B（右上）**：箭头朝左下（指向海面、船）。
  从 `+X` 向右，往海里方向是顺时针偏转，对应 `rotate_z < 0`（负值）。和你给的 `rz = -1.077365 rad` 符号一致。

2、平移的正负
- `trans[0]`（X）：向右为正 → A 在原点右侧，X 正；B 在原点左侧，X 负。
- `trans[1]`（Y）：向海里为正；雷达在岸线后方陆地，所以 Y 都是负数。
- `trans[2]`（Z）：向上为正；Z 微小值按标定结果保留即可。

对应你给的外参：
```
lidar_a:
  trans: [+4.523947, -3.433462, -0.08741]   ✔ 右、陆侧、略低于基准
  rotate_z_deg: 0.871803 （正值，逆时针，朝向船） ✔

lidar_b:
  trans: [-4.478518, -3.261041, -0.009265]  ✔ 左、陆侧、接近基准
  rotate_z_deg: -1.077365（负值，顺时针，朝向船） ✔
```

3、变换矩阵方向（配合你那段 Eigen 代码）
```cpp
// 结果：P_dock = T * P_lidar
Eigen::Affine3f buildLidarTransform(const RadarExtrinsic& ext) {
    Eigen::Affine3f trans = Eigen::Affine3f::Identity();
    trans.translation() = ext.trans;
    trans.rotate(Eigen::AngleAxisf(rad_z, Eigen::Vector3f::UnitZ()));
    trans.rotate(Eigen::AngleAxisf(rad_y, Eigen::Vector3f::UnitY()));
    trans.rotate(Eigen::AngleAxisf(rad_x, Eigen::Vector3f::UnitX()));
    return trans;
}
```
- 这个矩阵作用：**雷达坐标系点 → 码头世界坐标系点**，方向和图上布局完全匹配；
- 前提：角度是弧度、旋转顺序（固定世界轴 Z-Y-X）和标定定义一致；
- 逆变换 `T.inverse()`：码头世界点 → 雷达自身点，用来做投影、目标转到雷达视角。




## PCL 裁剪

核心思路：**编译时关掉不需要的模块、依赖、可选第三方；再按需只链接目标组件；最后剔除 VTK、CUDA 这类重依赖**，而不是把整个 PCL 全部编译打包。

### 1. 先分清模块
PCL 的模块列表（常用）：
- 必用轻量：`common`（点结构、基础数学）、`io`（读写 pcd、ply）、`filters`（VoxelGrid、统计去噪）、`kdtree`、`octree`
- 按需：`features`（FPFH、法向）、`registration`（ICP）、`segmentation`（RANSAC）、`surface`
- 很重、大部分嵌入式不需要：`visualization`（VTK 依赖大户）、`tools`、`examples`、`tests`、`cuda`、`gpu`

裁剪第一原则：**能不用的模块直接不编译**。

### 2. CMake 开关（最关键）
PCL 源码编译时通过 `-D` 控制，一套安全裁剪基准：
```bash
cmake .. \
  -DBUILD_visualization=OFF \
  -DBUILD_tools=OFF \
  -DBUILD_examples=OFF \
  -DBUILD_tests=OFF \
  -DBUILD_gpu=OFF \
  -DBUILD_cuda=OFF \
  -DWITH_VTK=OFF \
  -DWITH_CUDA=OFF \
  -DWITH_QT=OFF \
  -DWITH_OPENGL=OFF \
  -DWITH_PCAP=OFF \
  -DWITH_LIBUSB=OFF \
  -DWITH_OPENNI=OFF \
  -DWITH_OPENNI2=OFF \
  -DWITH_ENSENSO=OFF \
  -DWITH_DSSDK=OFF \
  -DWITH_RSSDK=OFF
```

- `BUILD_xxx`：控制是否编译该模块；
- `WITH_xxx`：控制是否引入外部可选依赖；
- 关掉 `WITH_VTK` 之后，`visualization` 模块基本就无法编译，也省掉 VTK 庞大依赖链。

如果你只需要滤波 + 点云读写，可以进一步：
```bash
-DBUILD_features=OFF \
-DBUILD_registration=OFF \
-DBUILD_segmentation=OFF \
-DBUILD_surface=OFF
```

### 3. 依赖裁剪
PCL 硬依赖：`Eigen`、`Boost`、`FLANN`。
- Eigen：头文件，体积很小，基本保留；
- Boost：PCL 很多版本只需要 boost 头文件（chrono、filesystem 等），可以只部署头文件，不部署 boost 动态库；新版本 PCL 逐步减少 boost；
- FLANN：如果只用 kdtree，评估是否可以替换成 `nanoflann`，完全去掉 FLANN。

可选依赖全部关闭：VTK、PCAP、各种深度相机 SDK。

### 4. 链接层面裁剪（工程侧）

不要直接 `find_package(PCL REQUIRED)`，它会把全部找到的组件拉进来。

显式指定需要的组件：
```cmake
find_package(PCL REQUIRED COMPONENTS common io filters kdtree)
```
然后只链接：
```cmake
target_link_libraries(your_app PRIVATE ${PCL_LIBRARIES})
```

如果是 C++ 静态交付：
- 编译 PCL 为静态库 `-DBUILD_SHARED_LIBS=OFF`；
- 再用 `ldd` 检查输出程序，剔除不需要的动态依赖；
- 注意：静态链接会增加程序体积，适合嵌入式离线部署。

### 5. 源码/头文件层面进一步精简

适合非常苛刻的嵌入式：
- 编译完成后，只保留 `include/pcl` 里你用到模块对应的头文件；
- 移除 `pcl/visualization`、`pcl/gpu` 等目录；
- 不推荐手动删源码，优先用 CMake 开关。

### 6. 替代方案

如果业务只是：下采样、直通滤波、统计去噪、简单 ICP 粗配准，裁剪完 PCL 依然偏大，工业上常用替换：
- `nanoflann`：KNN，替代 PCL kdtree；
- Eigen 手写简单几何、滤波；
- `Open3D` 按需编译（但它本身也不轻）；
- 自研点云算子。

### 7. 验证裁剪结果
编译完成后两条检查命令：
```bash
# 看库大小
du -sh lib/*
# 看程序依赖，确认没有 VTK、CUDA 等
ldd your_program
```

### 8. 风险提醒
- 关掉模块后，对应头文件、类（比如 `pcl::visualization`、`pcl::IterativeClosestPoint`）就不能用；
- 不同 PCL 版本 CMake 变量名字略有差异，以对应版本 `CMakeLists.txt` 为准；
- 交叉编译 ARM 时，还要保证 Eigen、Boost、FLANN 也是交叉编译版本，不然裁剪再好也会链接失败。


## 最小裁剪 PCL 编译脚本

目标：只保留 `common / io / filters / kdtree`，关闭 VTK、可视化、GPU、相机驱动、示例、测试。

> 前提说明
> 1. 你已经准备好交叉编译工具链，示例使用 `aarch64-linux-gnu-gcc` / `aarch64-linux-gnu-g++`；
> 2. 前置依赖：Eigen、Boost（头文件版优先）、FLANN 也需要是交叉编译版本；
> 3. 版本参考：PCL 1.12 / 1.13 稳定；新版变量名可能微调，以源码 `CMakeOptions.cmake` 为准；
> 4. 路径改成你自己的工具链、安装目录。

### 1. 工具链文件 `aarch64-toolchain.cmake`
```cmake
set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_SYSTEM_PROCESSOR aarch64)

set(TOOLCHAIN_ROOT "/opt/gcc-aarch64-linux-gnu")
set(CMAKE_C_COMPILER "${TOOLCHAIN_ROOT}/bin/aarch64-linux-gnu-gcc")
set(CMAKE_CXX_COMPILER "${TOOLCHAIN_ROOT}/bin/aarch64-linux-gnu-g++")

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)
```

### 2. 编译脚本 `build_pcl_min_arm.sh`
```bash
#!/bin/bash
set -e

# ========= 配置项，按需修改 =========
PCL_SRC_DIR="/path/to/pcl-source"
INSTALL_DIR="/path/to/pcl-aarch64-min"
TOOLCHAIN_FILE="./aarch64-toolchain.cmake"

# 前置依赖安装路径（Eigen、Boost、FLANN 交叉编译产物）
EIGEN_ROOT="/path/to/eigen-aarch64"
BOOST_ROOT="/path/to/boost-aarch64"
FLANN_ROOT="/path/to/flann-aarch64"
# ===================================

BUILD_DIR="${PCL_SRC_DIR}/build_arm_min"
rm -rf "${BUILD_DIR}"
mkdir -p "${BUILD_DIR}"
cd "${BUILD_DIR}"

cmake "${PCL_SRC_DIR}" \
  -DCMAKE_TOOLCHAIN_FILE="${TOOLCHAIN_FILE}" \
  -DCMAKE_INSTALL_PREFIX="${INSTALL_DIR}" \
  -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_SHARED_LIBS=ON \
  \
  # 只编译需要的模块
  -DBUILD_common=ON \
  -DBUILD_io=ON \
  -DBUILD_filters=ON \
  -DBUILD_kdtree=ON \
  -DBUILD_features=OFF \
  -DBUILD_registration=OFF \
  -DBUILD_segmentation=OFF \
  -DBUILD_surface=OFF \
  -DBUILD_keypoints=OFF \
  -DBUILD_ml=OFF \
  -DBUILD_octree=OFF \
  -DBUILD_recognition=OFF \
  -DBUILD_stereo=OFF \
  -DBUILD_tracking=OFF \
  -DBUILD_visualization=OFF \
  \
  # 关闭示例、测试、工具、GPU、CUDA
  -DBUILD_examples=OFF \
  -DBUILD_tests=OFF \
  -DBUILD_tools=OFF \
  -DBUILD_gpu=OFF \
  -DBUILD_cuda=OFF \
  \
  # 关闭所有可选第三方依赖
  -DWITH_VTK=OFF \
  -DWITH_QT=OFF \
  -DWITH_OPENGL=OFF \
  -DWITH_PCAP=OFF \
  -DWITH_LIBUSB=OFF \
  -DWITH_OPENNI=OFF \
  -DWITH_OPENNI2=OFF \
  -DWITH_ENSENSO=OFF \
  -DWITH_DSSDK=OFF \
  -DWITH_RSSDK=OFF \
  -DWITH_PNG=OFF \
  -DWITH_JPEG=OFF \
  -DWITH_TIFF=OFF \
  \
  # 引导 CMake 找到交叉编译好的依赖
  -DEIGEN_INCLUDE_DIR="${EIGEN_ROOT}/include" \
  -DBOOST_ROOT="${BOOST_ROOT}" \
  -DFLANN_ROOT="${FLANN_ROOT}"

make -j$(nproc)
make install

echo "Install done -> ${INSTALL_DIR}"
```

执行：
```bash
chmod +x build_pcl_min_arm.sh
./build_pcl_min_arm.sh
```

### 3. 业务工程 CMake 引入（重点）
不要 `find_package(PCL REQUIRED)` 拉全量，显式指定组件：
```cmake
set(PCL_DIR "/path/to/pcl-aarch64-min/share/pcl-1.13")
find_package(PCL REQUIRED COMPONENTS common io filters kdtree)

include_directories(${PCL_INCLUDE_DIRS})
link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})

target_link_libraries(your_app PRIVATE ${PCL_LIBRARIES})
```

### 4. 静态库版本
如果要静态交付，修改 cmake 参数：
```bash
-DBUILD_SHARED_LIBS=OFF
```
注意：静态链接时，要保证 Boost、FLANN 同样编译为静态，并且处理好 `--whole-archive` 顺序问题，ARM 静态链接坑更多。

### 5. 校验裁剪结果
编译安装完成后：
```bash
# 查看库体积
du -sh ${INSTALL_DIR}/lib
# 查看程序依赖，确认没有 VTK、OpenGL 等重依赖
aarch64-linux-gnu-ldd your_app
```

### 6. 常见问题

- 如果只做简单 KNN，评估把 FLANN 替换成 nanoflann，直接砍掉 FLANN 依赖；
- 部分旧版 PCL 模块开关名字不一样，报错时看源码 `CMakeOptions.cmake`；
- 交叉编译 Boost 尽量只编译头文件库，减少 `.so` 依赖；
- 如果是 32 位 ARM（armhf），把工具链和 `CMAKE_SYSTEM_PROCESSOR` 改成对应。