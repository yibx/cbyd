/**
 * @file    main.cpp
 * @brief   capture_box_demo — 采集盒 SRT 远程客户端
 *
 * ====== 功能概述 ======
 * 本程序通过 SRT 协议远程连接采集盒ARM，实现:
 *   - 控制通道 (TCP-like SRT): 发送配置命令 / 启停推流 / 查询状态
 *   - 数据通道 (UDP-based SRT): 接收原始 YUV 图像帧
 *
 * ====== 通信架构 ======
 *
 *   控制通道 (SRT, port 31000) — 全程存活
 *     → 配置解串器 (c0/c1)
 *     → 启停采集管线 (s)
 *     → 设置帧率 (fps)
 *     → 启停推流 (start/stop)
 *     → 热重启 (rst)
 *     → 查询状态 (stat)
 *
 *   数据通道 (SRT, port 31001+cam_id) — start 时创建, 1 通道 1 线程
 *     → SrtReceiver::recvLoop() 阻塞接收 srt_recvmsg
 *     → 解析 pcie_image_data_t 头部
 *     → 可选存盘 (start N)
 *
 * ====== 端口映射 ======
 *   控制端口: 31000
 *   数据端口: 31001 + cam_id (cam_id 由 ARM 相机配置决定)
 *   例: OX08B_1ch → cam 0,4 → port 31001,31005
 *       ISX031_2ch → cam 0,1,4,5 → port 31001,31002,31005,31006
 *
 * ====== 数据格式 ======
 *   SRT 消息 = pcie_image_data_t 头 (含帧号/分辨率/时间戳/数据长度)
 *             + UYVY 原始像素 (width * height * 2 bytes)
 *
 * 用法: ./capture_box_demo <server_ip>
 *       例: ./capture_box_demo 192.168.1.100
 */

#include "port_connect.h"
#include "srt_controller.h"
#include "srt_receiver.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cctype>
#include <chrono>
#include <iostream>
#include <sys/stat.h>
#include <memory>
#include <thread>
#include <vector>

#define MAX_CHANNELS 8
static bool g_save_to_file = false;
static bool g_receiver_active[MAX_CHANNELS] = {false};

// 判断 ARM 响应是否为错误
static bool is_error(const std::string& resp)
{
    return resp.size() >= 3 && strncmp(resp.c_str(), "ERR", 3) == 0;
}

// 帧回调 save_to_file 为 true 时每帧独立存 .raw
static SrtReceiver::FrameCallback make_frame_callback(int ch)
{
    return [ch](const pcie_image_data_t& hdr, const uint8_t* payload, uint32_t sz)
    {
        if (g_save_to_file)
        {
            std::string dir = "../uyvy/";
            mkdir(dir.c_str(), 0755);  // 目录存在则忽略, 不存在则创建
            char fn[256];
            snprintf(fn, sizeof(fn), "%s%lu_%d_%ux%u.raw", dir.c_str(), hdr.image_info_meta.timestamp, 31001 + ch, hdr.image_info_meta.width, hdr.image_info_meta.height);
            FILE *fp = fopen(fn, "wb");
            if (fp)
            {
                fwrite(payload, 1, sz, fp);
                fclose(fp);
            }
        }
        std::cout << "recv CHN:" << ch << " " << hdr.image_info_meta.width << "x"
                  << hdr.image_info_meta.height << ", size: " << sz
                  << " timestamp:" << hdr.image_info_meta.timestamp
                  << " idx:" << hdr.image_info_meta.frame_index << std::endl;
    };
}

// 命令  用户短名 → ARM 线协议长名
static std::string expand_command(const std::string& line)
{
    if (line.empty())
    {
        return line;
    }

    char token[64];
    sscanf(line.c_str(), "%63s", token);

    // SRT 流控
    if (strcmp(token, "fps") == 0)
    {
        int fps = 30;
        sscanf(line.c_str(), "%*s %d", &fps);
        // 只允许能整除 30 的 fps
        if (fps <= 0 || 30 % fps != 0)
        {
            printf("  [warn] invalid fps=%d, must be 1/2/3/5/6/10/15/30, using 5\n", fps);
            fps = 5;
        }
        char buf[128];
        snprintf(buf, sizeof(buf), SRT_CMD_STREAM_FPS " %d", fps);
        return buf;
    }
    if (strcmp(token, "start") == 0)
    {
        int limit = 0;
        sscanf(line.c_str(), "%*s %d", &limit);
        char buf[128];
        if (limit > 0)
        {
            snprintf(buf, sizeof(buf), SRT_CMD_STREAM_START " %d", limit);
        }
        else
        {
            snprintf(buf, sizeof(buf), "%s", SRT_CMD_STREAM_START);
        }
        return buf;
    }
    if (strcmp(token, "stop") == 0)
    {
        return SRT_CMD_STREAM_STOP;
    }
    // RELAY 命令
    if (strcmp(token, "c0") == 0)
    {
        return std::string(CMD_CAMERA_SETUP " 0 ") + line.substr(3);
    }
    if (strcmp(token, "c1") == 0)
    {
        return std::string(CMD_CAMERA_SETUP " 1 ") + line.substr(3);
    }
    if (strcmp(token, "s") == 0)
    {
        return CMD_START_STREAMING;
    }
    if (strcmp(token, "rst") == 0)
    {
        return CMD_RESTART;
    }

    // 透传
    return line;
}

static void print_help()
{
    printf("commands:\n");
    printf("  c0/c1 <filename>    配置解串器通道 <ch> <filename>\n");
    printf("  s                   通知 ARM 开流\n");
    printf("  fps <n>             设置帧率 <n>\n");
    printf("  start [limit]       开 SRT 流 [limit]\n");
    printf("  stop                关 SRT 流\n");
    printf("  rst                 热重启\n");
    printf("  q                   退出\n");
}

int main(int argc, char* argv[])
{
    if (argc < 2)
    {
        printf("usage: %s <server_ip>\n", argv[0]);
        printf("  e.g. %s 192.168.1.100\n", argv[0]);
        return 1;
    }

    std::string srv_ip = argv[1];

    srt_startup();

    // 建立控制通道 (port 31000) — 全程存活
    SrtController ctrl;
    if (!ctrl.connect(srv_ip))
    {
        printf("ERR: control channel connect failed\n");
        srt_cleanup();
        return 1;
    }

    printf("\n=== capture_box_demo ===\n");
    printf("server: %s\n", srv_ip.c_str());
    printf("control: %s:31000\n", srv_ip.c_str());
    printf("tip: 'start' to begin, 'q' to quit\n");
    print_help();

    // 数据通道固定连接 8 个端口, 连不上跳过
    std::vector<std::unique_ptr<SrtReceiver>> receivers;

    std::string line;
    while (true)
    {
        printf("\n> ");
        std::getline(std::cin, line);
        if (line.empty())
        {
            continue;
        }
        if (line == "q")
        {
            printf("\nbye.\n");
            srt_cleanup();
            exit(0);
        }

        // start [limit]: 无通道则先创建, 然后通知 ARM 开 SRT 流
        if (strncmp(line.c_str(), "start", 5) == 0)
        {
            // 若未创建数据通道, 自动创建
            if (receivers.empty())
            {
                printf("  [info] no receivers yet, creating...\n");
                printf("  [info] waiting 1s for ARM SRT threads...\n");
                // 先发 s 命令确保 ARM 端管线已启动
                ctrl.sendCmd(expand_command("s"));
                std::this_thread::sleep_for(std::chrono::seconds(1));

                printf("  [info] creating up to %d data receivers...\n", MAX_CHANNELS);
                for (int ch = 0; ch < MAX_CHANNELS; ch++)
                {
                    if (g_receiver_active[ch])
                    {
                        printf("  ch%d already connected, skip\n", ch);
                        continue;
                    }
                    auto rx = std::make_unique<SrtReceiver>();
                    if (rx->connect(srv_ip, ch))
                    {
                        rx->start(make_frame_callback(ch));
                        receivers.push_back(std::move(rx));
                        g_receiver_active[ch] = true;
                        printf("  ch%d connected\n", ch);
                    }
                    else
                    {
                        printf("  [info] ch%d connect failed\n", ch);
                    }
                }
                printf("  [info] %zu/%d receivers connected\n", receivers.size(), MAX_CHANNELS);
            }

            // 解析 limit → 决定是否存图
            int limit = 0;
            sscanf(line.c_str(), "%*s %d", &limit);
            g_save_to_file = (limit > 0);

            printf("  [info] %zu receiver(s) active, sending start to ARM\n", receivers.size());

            // 转发 start 命令到 ARM
            std::string resp = ctrl.sendCmd(expand_command(line));
            printf("  %s\n", resp.c_str());
            if (is_error(resp))
            {
                printf("  [warn] ARM returned error\n");
            }
            continue;
        }

        // stop: 只通知 ARM 关流, receivers 保持 alive 等下一次 start
        if (line == "stop")
        {
            std::string resp = ctrl.sendCmd(expand_command(line));
            printf("  %s\n", resp.c_str());
            printf("  [info] streaming stopped (receivers alive)\n");
            continue;
        }

        // s: 通知 ARM 开流, 无通道则创建
        if (line == "s")
        {
            std::string resp = ctrl.sendCmd(expand_command(line));
            printf("  %s\n", resp.c_str());

            if (!receivers.empty())
            {
                printf("  [info] %zu receivers already connected, skip creation\n", receivers.size());
                continue;
            }

            printf("  [info] waiting 1s for ARM SRT threads...\n");
            std::this_thread::sleep_for(std::chrono::seconds(1));

            printf("  [info] creating up to %d data receivers...\n", MAX_CHANNELS);
            for (int ch = 0; ch < MAX_CHANNELS; ch++)
            {
                if (g_receiver_active[ch])
                {
                    printf("  ch%d already connected, skip\n", ch);
                    continue;
                }
                auto rx = std::make_unique<SrtReceiver>();
                if (rx->connect(srv_ip, ch))
                {
                    rx->start(make_frame_callback(ch));
                    receivers.push_back(std::move(rx));
                    g_receiver_active[ch] = true;
                    printf("  ch%d connected\n", ch);
                }
                else
                {
                    printf("  [info] ch%d connect failed\n", ch);
                }
            }
            printf("  [info] %zu/%d receivers connected\n", receivers.size(), MAX_CHANNELS);
            continue;
        }

        // rst: 热重启 → 销毁旧 receivers + 重连控制通道
        if (line == "rst")
        {
            std::string resp = ctrl.sendCmd(expand_command(line));
            printf("  %s\n", resp.c_str());

            printf("  [info] destroying %zu receivers...\n", receivers.size());
            for (auto& r : receivers)
            {
                r->stop();
                r->join();
            }
            receivers.clear();
            memset(g_receiver_active, 0, sizeof(g_receiver_active));

            printf("  [info] waiting 1s for ARM restart...\n");
            ctrl.disconnect();
            std::this_thread::sleep_for(std::chrono::seconds(1));

            printf("  [info] reconnecting control channel (port 31000)...\n");
            if (!ctrl.connect(srv_ip))
            {
                printf("  [ERROR] control reconnect failed\n");
            }
            else
            {
                printf("  [info] control reconnected\n");
            }
            continue;
        }

        // 其他命令 (c0/c1/fps 等) → 控制通道透传
        std::string resp = ctrl.sendCmd(expand_command(line));
        printf("  %s\n", resp.c_str());
    }

    // 清理
    printf("\nshutting down...\n");
    for (auto& r : receivers)
    {
        r->stop();
        r->join();
    }
    receivers.clear();

    ctrl.disconnect();
    srt_cleanup();
    printf("done.\n");
    return 0;
}
