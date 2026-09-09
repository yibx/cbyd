#include "srt_controller.h"
#include <arpa/inet.h>
#include <cstdio>
#include <cstring>

// 建立与 ARM 采集盒的控制连接 (port 31000), 全程存活
bool SrtController::connect(const std::string& server_ip)
{
    m_sock = srt_create_socket();
    if (m_sock == SRT_INVALID_SOCK)
    {
        printf("ERR: srt_create_socket failed: %s\n", srt_getlasterror_str());
        return false;
    }

    int live   = 1;
    int lat_ms = 50;
    int msgapi = 1;
    int rcvto  = 3000;
    srt_setsockflag(m_sock, SRTO_TRANSTYPE,    &live,   sizeof(live));
    srt_setsockflag(m_sock, SRTO_LATENCY,      &lat_ms, sizeof(lat_ms));
    srt_setsockflag(m_sock, SRTO_MESSAGEAPI,   &msgapi, sizeof(msgapi));
    srt_setsockflag(m_sock, SRTO_RCVTIMEO,     &rcvto,  sizeof(rcvto));

    sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port   = htons(31000);
    inet_pton(AF_INET, server_ip.c_str(), &addr.sin_addr);

    if (srt_connect(m_sock, (sockaddr*)&addr, sizeof(addr)) == SRT_ERROR)
    {
        printf("ERR: srt_connect failed: %s\n", srt_getlasterror_str());
        srt_close(m_sock);
        m_sock = SRT_INVALID_SOCK;
        return false;
    }

    printf("[CTRL] connected to %s:31000\n", server_ip.c_str());
    return true;
}

// 发送命令并阻塞等待ARM响应, 返回去掉换行后的响应字符串
std::string SrtController::sendCmd(const std::string& cmd)
{
    if (m_sock == SRT_INVALID_SOCK)
    {
        return "ERR not connected";
    }

    std::string line = cmd + "\n";
    int ret = srt_sendmsg(m_sock, line.c_str(), line.size(), -1, false);
    if (ret == SRT_ERROR)
    {
        return "ERR send failed: " + std::string(srt_getlasterror_str());
    }

    char buf[1024];
    int n = srt_recvmsg(m_sock, buf, sizeof(buf) - 1);
    if (n <= 0)
    {
        return "ERR recv timeout";
    }

    buf[n] = '\0';
    // 去掉末尾换行
    while (n > 0 && (buf[n - 1] == '\n' || buf[n - 1] == '\r'))
    {
        buf[--n] = '\0';
    }
    return std::string(buf, n);
}

// 关闭控制通道 socket
void SrtController::disconnect()
{
    if (m_sock != SRT_INVALID_SOCK)
    {
        srt_close(m_sock);
    }
    m_sock = SRT_INVALID_SOCK;
}
