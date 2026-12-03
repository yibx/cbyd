#pragma once
#include <srt/srt.h>
#include <atomic>
#include <cstdint>
#include <functional>
#include <string>
#include <thread>
#include <vector>

#include "port_connect.h"

class SrtReceiver{
public:
    using FrameCallback = std::function<void(const pcie_image_data_t& hdr, const uint8_t* payload, uint32_t size)>;

    bool connect(const std::string& server_ip, int ch_id);
    bool isOpen() const
    {
        return m_sock != SRT_INVALID_SOCK;
    }
    void start(FrameCallback cb);
    void stop();
    void join();
    ~SrtReceiver();

private:
    void recvLoop();

    int              m_ch    = 0;
    SRTSOCKET        m_sock  = SRT_INVALID_SOCK;
    std::thread      m_thread;
    std::atomic<bool> m_running{false};
    FrameCallback    m_callback;
    std::vector<uint8_t> m_buf;
};
