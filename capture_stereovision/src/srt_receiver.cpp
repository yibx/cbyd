#include "srt_receiver.h"
#include <arpa/inet.h>
#include <chrono>
#include <cstdio>
#include <cstring>

// 创建 SRT socket 并连接到 ARM 采集盒数据端口 (31001+ch_id)
bool SrtReceiver::connect(const std::string& server_ip, int ch_id)
{
    m_ch   = ch_id;
    m_sock = srt_create_socket();
    if (m_sock == SRT_INVALID_SOCK)
    {
        return false;
    }

    int live     = 1;
    int lat_ms   = 20;
    int msgapi   = 1;
    int rcvto    = -1;
    int mss      = 1400;
    int fc       = 300000;
    int tlpkt    = 1;
    int rcvbuf   = 400000000;  // 400MB 接收缓冲区
    int contimeo = 1000;       // 连接超时 1s

    srt_setsockflag(m_sock, SRTO_TRANSTYPE,   &live,     sizeof(live));
    srt_setsockflag(m_sock, SRTO_LATENCY,     &lat_ms,   sizeof(lat_ms));
    srt_setsockflag(m_sock, SRTO_MESSAGEAPI,  &msgapi,   sizeof(msgapi));
    srt_setsockflag(m_sock, SRTO_RCVTIMEO,    &rcvto,    sizeof(rcvto));
    srt_setsockflag(m_sock, SRTO_MSS,         &mss,      sizeof(mss));
    srt_setsockflag(m_sock, SRTO_FC,          &fc,       sizeof(fc));
    srt_setsockflag(m_sock, SRTO_TLPKTDROP,   &tlpkt,    sizeof(tlpkt));
    srt_setsockflag(m_sock, SRTO_RCVBUF,      &rcvbuf,   sizeof(rcvbuf));
    srt_setsockflag(m_sock, SRTO_CONNTIMEO,   &contimeo, sizeof(contimeo));

    int       payload_size = 1356;
    int64_t   input_bw     = 0;            // 0=不限速
    srt_setsockflag(m_sock, SRTO_PAYLOADSIZE, &payload_size, sizeof(payload_size));
    srt_setsockflag(m_sock, SRTO_INPUTBW,     &input_bw,     sizeof(input_bw));
    srt_setsockflag(m_sock, SRTO_CONGESTION,  "default", 7);

    sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port   = htons(31001 + ch_id);
    inet_pton(AF_INET, server_ip.c_str(), &addr.sin_addr);

    if (srt_connect(m_sock, (sockaddr*)&addr, sizeof(addr)) == SRT_ERROR)
    {
        srt_close(m_sock);
        m_sock = SRT_INVALID_SOCK;
        return false;
    }

    printf("[RX ch%d] connected to %s:%d\n", ch_id, server_ip.c_str(), 31001 + ch_id);
    return true;
}

// 启动接收线程, 每收到一帧调用 cb 回调
void SrtReceiver::start(FrameCallback cb)
{
    m_callback = std::move(cb);
    m_running  = true;
    m_thread   = std::thread(&SrtReceiver::recvLoop, this);
}

// 通知接收线程退出循环 (异步, 需配合 join)
void SrtReceiver::stop()
{
    m_running = false;
}

// 等待接收线程退出
void SrtReceiver::join()
{
    if (m_thread.joinable())
    {
        m_thread.join();
    }
}

// 析构: 兜底关闭未释放的 socket
SrtReceiver::~SrtReceiver()
{
    // 正常流程: recvLoop 退出时已 close 并置 INVALID_SOCK，此处为安全兜底
    if (m_sock != SRT_INVALID_SOCK)
    {
        srt_close(m_sock);
        m_sock = SRT_INVALID_SOCK;
    }
}

// 接收主循环: srt_recvmsg 阻塞取帧 → 解析头部 → 回调 → 统计
void SrtReceiver::recvLoop()
{
    // 预分配: 头部 + 最大 4K UYVY 帧
    size_t max_sz = sizeof(pcie_image_data_t) + 3840 * 2160 * 2;
    m_buf.resize(max_sz);

    // 消费耗时统计 (每60帧输出一次)
    using clock = std::chrono::steady_clock;
    auto last_recv_ts = clock::now();
    bool first_frame = true;
    int  stat_cnt     = 0;
    int64_t gap_us_sum   = 0, gap_us_min = INT64_MAX, gap_us_max = 0;
    int64_t cb_us_sum    = 0, cb_us_min  = INT64_MAX, cb_us_max  = 0;

    while (m_running)
    {
        int n = srt_recvmsg(m_sock, (char*)m_buf.data(), m_buf.size());
        if (n <= 0)
        {
            continue;
        }
        auto t_after_recv = clock::now();

        if (first_frame)
        {
            first_frame = false;
            last_recv_ts = t_after_recv;
        }

        if (n < (int)sizeof(pcie_image_data_t))
        {
            printf("[RX ch%d] short frame: %d < %zu\n", m_ch, n, sizeof(pcie_image_data_t));
            last_recv_ts = t_after_recv;
            continue;
        }

        const auto* hdr = reinterpret_cast<const pcie_image_data_t*>(m_buf.data());
        uint32_t imgsz  = hdr->image_info_meta.img_size;
        uint32_t expect = sizeof(pcie_image_data_t) + imgsz;

        if (n != (int)expect)
        {
            printf("[RX ch%d] size mismatch: got %d, expect %u (img_size=%u)\n",
                   m_ch, n, expect, imgsz);
            last_recv_ts = t_after_recv;
            continue;
        }

        const uint8_t* payload = m_buf.data() + sizeof(pcie_image_data_t);
        m_callback(*hdr, payload, imgsz);
        auto t_after_cb = clock::now();

        // 统计间隔和回调耗时
        int64_t gap_us = std::chrono::duration_cast<std::chrono::microseconds>(t_after_recv - last_recv_ts).count();
        int64_t cb_us  = std::chrono::duration_cast<std::chrono::microseconds>(t_after_cb - t_after_recv).count();
        last_recv_ts = t_after_cb;

        stat_cnt++;
        gap_us_sum += gap_us; cb_us_sum += cb_us;
        if (gap_us < gap_us_min) gap_us_min = gap_us;
        if (gap_us > gap_us_max) gap_us_max = gap_us;
        if (cb_us  < cb_us_min)  cb_us_min  = cb_us;
        if (cb_us  > cb_us_max)  cb_us_max  = cb_us;

        if (stat_cnt >= 60)
        {
            printf("[RX ch%d] STATS %d frames: recv_gap min/avg/max=%lld/%lld/%lld us  "
                   "callback min/avg/max=%lld/%lld/%lld us\n",
                   m_ch, stat_cnt,
                   (long long)gap_us_min, (long long)(gap_us_sum/stat_cnt), (long long)gap_us_max,
                   (long long)cb_us_min,  (long long)(cb_us_sum/stat_cnt),  (long long)cb_us_max);
            stat_cnt = 0;
            gap_us_sum = 0; gap_us_min = INT64_MAX; gap_us_max = 0;
            cb_us_sum  = 0; cb_us_min  = INT64_MAX; cb_us_max  = 0;
        }
    }

    srt_close(m_sock);
    m_sock = SRT_INVALID_SOCK;
    printf("[RX ch%d] stopped\n", m_ch);
}
