#include "srt_capture_workflow.h"
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <chrono>
#include <unistd.h>
#include "Logger.h"

SrtCaptureWorkflow::SrtCaptureWorkflow(const std::string& server_ip)
    : SrtCaptureWorkflow(server_ip, "DEV_DEFAULT")
{}

SrtCaptureWorkflow::SrtCaptureWorkflow(const std::string& server_ip,
                                       const std::string& dev_tag)
    : m_server_ip(server_ip),
      m_dev_tag(dev_tag),
      m_enable_save(false)
{
    m_last_save_tp = std::chrono::steady_clock::now();
    m_save_dir = "./uyvy/" + m_dev_tag + "/";
    LOG_INFO("SRT_CAPTURE", "保存目录:" + m_save_dir + "，初始开启图像保存");
    
}

SrtCaptureWorkflow::~SrtCaptureWorkflow()
{
    stopWorkflow();
    waitWorkflowDone();
    destroyAllReceivers();
    m_ctrl.disconnect();
}

void SrtCaptureWorkflow::enableSave(bool enable)
{
    m_enable_save = enable;
    if (enable)
    {
        std::string log_msg = m_dev_tag + "[CTRL]已开启图像保存";
        LOG_INFO("SRT_CAPTURE", log_msg);
    }
    else
    {
        std::string log_msg = m_dev_tag + "[CTRL]已关闭图像保存，仅接收帧不写入磁盘";
        LOG_INFO("SRT_CAPTURE", log_msg);
    }
}

bool SrtCaptureWorkflow::getSaveStatus() const
{
    return m_enable_save.load();
}

bool SrtCaptureWorkflow::startWorkflow()
{
    if (!m_ctrl.connect(m_server_ip))
    {
        std::string log_msg = m_dev_tag + "[FATAL] Control channel connect failed: " + m_server_ip + ":31000";
        LOG_ERROR("SRT_CAPTURE", log_msg);
        return false;
    }
    std::string log_msg = m_dev_tag + "[OK] Control channel connected " + m_server_ip + ":31000";
    LOG_INFO("SRT_CAPTURE", log_msg);

    m_work_thread = std::thread(&SrtCaptureWorkflow::workflowThreadFunc, this);
    return true;
}

void SrtCaptureWorkflow::waitWorkflowDone()
{
    if (m_work_thread.joinable())
        m_work_thread.join();
}

void SrtCaptureWorkflow::stopWorkflow()
{
    m_workflow_running = false;
}

bool SrtCaptureWorkflow::isError(const std::string& resp)
{
    return resp.size() >= 3 && strncmp(resp.c_str(), "ERR", 3) == 0;
}

std::function<void(const pcie_image_data_t&, const uint8_t*, uint32_t)>
SrtCaptureWorkflow::makeFrameCallback(int ch)
{
    // this引用捕获，直接操作类原子成员
    return [this, ch](const pcie_image_data_t& hdr, const uint8_t* payload, uint32_t sz)
    {
        auto now = std::chrono::steady_clock::now();
        // 计算间隔秒数
        auto diff_sec = std::chrono::duration_cast<std::chrono::seconds>(now - m_last_save_tp).count();

        // 开启保存 且 距离上次完整保存已满1小时
        if (m_enable_save.load() && diff_sec >= 3600)
        {
            // 1. 保存当前通道帧
            char fn[256];
            snprintf(fn, sizeof(fn), "%s%lu_ch%d_%ux%u.raw",
                     m_save_dir.c_str(),
                     hdr.image_info_meta.timestamp, ch,
                     hdr.image_info_meta.width, hdr.image_info_meta.height);
            FILE* fp = fopen(fn, "wb");
            if (fp)
            {
                fwrite(payload, 1, sz, fp);
                fclose(fp);
                std::string log_msg = m_dev_tag + "[SAVE 1FPS] " + fn;
                LOG_INFO("SRT_CAPTURE", log_msg);
            }

            // 2. 原子计数+1（当前周期已保存通道+1）
            int curr_cnt = m_recv_ch_cnt_.fetch_add(1, std::memory_order_acq_rel) + 1;

            // 3. 两路都保存完成：重置计时起点，清空计数
            if (curr_cnt >= m_total_ch)
            {
                m_last_save_tp = now;
                m_recv_ch_cnt_.store(0, std::memory_order_release);
                std::string log_msg = m_dev_tag + "[INFO] 两路通道均完成定时保存，刷新计时起点";
                LOG_INFO("SRT_CAPTURE", log_msg);
            }
        }

        // 原有日志打印逻辑不变
        std::string log_msg = m_dev_tag + "[INFO] recv CHN:" + std::to_string(ch) +
                              " " + std::to_string(hdr.image_info_meta.width) + "x" +
                              std::to_string(hdr.image_info_meta.height) +
                              " size:" + std::to_string(sz) +
                              " ts:" + std::to_string(hdr.image_info_meta.timestamp);
        LOG_INFO("SRT_CAPTURE", log_msg);
    };
}

std::string SrtCaptureWorkflow::expandCommand(const std::string& line)
{
    if (line.empty()) return line;
    char token[64];
    sscanf(line.c_str(), "%63s", token);

    if (strcmp(token, "fps") == 0)
    {
        int fps = 30;
        sscanf(line.c_str(), "%*s %d", &fps);
        if (fps <= 0 || 30 % fps != 0)
        {
            std::string log_msg = m_dev_tag + "[WARN] invalid fps=" + std::to_string(fps) + ", use 5";
            LOG_INFO("SRT_CAPTURE", log_msg);
            fps = 5;
        }
        char buf[128];
        snprintf(buf, sizeof(buf), SRT_CMD_STREAM_FPS " %d", fps);
        return buf;
    }
    if (strcmp(token, "start") == 0) return SRT_CMD_STREAM_START;
    if (strcmp(token, "stop") == 0) return SRT_CMD_STREAM_STOP;
    if (strcmp(token, "c0") == 0) return std::string(CMD_CAMERA_SETUP " 0 ") + line.substr(3);
    if (strcmp(token, "c1") == 0) return std::string(CMD_CAMERA_SETUP " 1 ") + line.substr(3);
    if (strcmp(token, "s") == 0) return CMD_START_STREAMING;
    if (strcmp(token, "rst") == 0) return CMD_RESTART;

    return line;
}

int SrtCaptureWorkflow::sendCtrlCmd(const std::string& cmd_str)
{
    std::string log_msg = m_dev_tag + "[CMD] " + cmd_str;
    LOG_INFO("SRT_CAPTURE", log_msg);
    std::string full = expandCommand(cmd_str);
    std::string resp = m_ctrl.sendCmd(full);
    log_msg = m_dev_tag + "[ARM RESP] " + resp;
    LOG_INFO("SRT_CAPTURE", log_msg);
    if (isError(resp))
    {
        log_msg = m_dev_tag + "[ERROR] ARM return error";
        LOG_ERROR("SRT_CAPTURE", log_msg);
        return -1;
    }
    return 0;
}

int SrtCaptureWorkflow::createAllReceivers()
{
    if (!m_receivers.empty())
    {
        std::string log_msg = m_dev_tag + "[INFO] Receivers already created, skip";
        LOG_INFO("SRT_CAPTURE", log_msg);
        return 0;
    }
    std::string log_msg = m_dev_tag + "[INFO] Wait 1s for ARM SRT thread init...";
    LOG_INFO("SRT_CAPTURE", log_msg);
    std::this_thread::sleep_for(std::chrono::seconds(1));

    for (int ch = 0; ch < MAX_CHANNELS; ch++)
    {
        if (m_receiver_active[ch])
        {
            log_msg = m_dev_tag + "[INFO] ch" + std::to_string(ch) + " already connected";
            LOG_INFO("SRT_CAPTURE", log_msg);
            continue;
        }
        auto rx = std::make_unique<SrtReceiver>();
        if (rx->connect(m_server_ip, ch))
        {
            rx->start(makeFrameCallback(ch));
            m_receivers.push_back(std::move(rx));
            m_receiver_active[ch] = true;
            log_msg = m_dev_tag + "[OK] ch" + std::to_string(ch) + " connected";
            LOG_INFO("SRT_CAPTURE", log_msg);
        }
        else
        {
            log_msg = m_dev_tag + "[SKIP] ch" + std::to_string(ch) + " connect failed";
            LOG_INFO("SRT_CAPTURE", log_msg);
        }
    }
    log_msg = m_dev_tag + "[INFO] Created " + std::to_string(m_receivers.size()) + "/" + std::to_string(MAX_CHANNELS) + " receivers";
    LOG_INFO("SRT_CAPTURE", log_msg);
    return 0;
}

void SrtCaptureWorkflow::destroyAllReceivers()
{
    std::string log_msg = m_dev_tag + "[INFO] Destroy all receivers...";
    LOG_INFO("SRT_CAPTURE", log_msg);
    for (auto& r : m_receivers)
    {
        r->stop();
        r->join();
    }
    m_receivers.clear();
    memset(m_receiver_active, 0, sizeof(m_receiver_active));
    log_msg = m_dev_tag + "[INFO] All receivers destroyed";
    LOG_INFO("SRT_CAPTURE", log_msg);
}

void SrtCaptureWorkflow::workflowThreadFunc()
{
    m_workflow_running = true;
    m_workflow_finished = false;

    std::string log_msg = "========== [" + m_dev_tag + "] Continuous Capture Start (1FPS Save) ==========\nIP: " + m_server_ip + " SaveDir:" + m_save_dir;
    LOG_INFO("SRT_CAPTURE", log_msg);

    if (sendCtrlCmd("c0 alg_ox08b_1_ch_96717_slave.json") != 0)
        goto abort_workflow;
    if (sendCtrlCmd("c1 alg_ox08b_1_ch_96717_slave.json") != 0)
        goto abort_workflow;
    if (sendCtrlCmd("s") != 0)
        goto abort_workflow;
    createAllReceivers();
    if (sendCtrlCmd("fps 2") != 0)
        goto abort_workflow;
    if (sendCtrlCmd("start") != 0)
        goto abort_workflow;

    log_msg = m_dev_tag + "[INFO] Enter capture loop";
    LOG_INFO("SRT_CAPTURE", log_msg);
    while (m_workflow_running)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }

    log_msg = m_dev_tag + "[INFO] Stop signal received, closing stream";
    LOG_INFO("SRT_CAPTURE", log_msg);
    sendCtrlCmd("stop");

abort_workflow:
    destroyAllReceivers();
    log_msg = m_dev_tag + "[INFO] Capture Task Exit";
    LOG_INFO("SRT_CAPTURE", log_msg);
    m_workflow_running = false;
    m_workflow_finished = true;
}
