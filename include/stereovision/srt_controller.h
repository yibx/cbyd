#pragma once
#include <srt/srt.h>
#include <string>

class SrtController{
public:
    bool        connect(const std::string& server_ip);
    std::string sendCmd(const std::string& cmd);
    void        disconnect();

private:
    SRTSOCKET m_sock = SRT_INVALID_SOCK;
};
