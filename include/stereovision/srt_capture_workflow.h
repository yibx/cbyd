#ifndef SRT_CAPTURE_WORKFLOW_H
#define SRT_CAPTURE_WORKFLOW_H

#include "port_connect.h"
#include "srt_controller.h"
#include "srt_receiver.h"
#include <string>
#include <vector>
#include <memory>
#include <thread>
#include <atomic>
#include <functional>
#include <chrono>

#define MAX_CHANNELS 8

class SrtCaptureWorkflow
{
public:
    explicit SrtCaptureWorkflow(const std::string& server_ip,
                                const std::string& dev_tag);
    explicit SrtCaptureWorkflow(const std::string& server_ip);

    ~SrtCaptureWorkflow();

    SrtCaptureWorkflow(const SrtCaptureWorkflow&) = delete;
    SrtCaptureWorkflow& operator=(const SrtCaptureWorkflow&) = delete;
    SrtCaptureWorkflow(SrtCaptureWorkflow&&) noexcept = default;
    SrtCaptureWorkflow& operator=(SrtCaptureWorkflow&&) noexcept = default;

    bool startWorkflow();
    void waitWorkflowDone();
    void stopWorkflow();
    bool isRunning() const { return m_workflow_running.load(); }
    bool isFinished() const { return m_workflow_finished.load(); }

    // 外部调用开关：代码内控制保存启停
    void enableSave(bool enable);
    bool getSaveStatus() const;

private:
    std::function<void(const pcie_image_data_t&, const uint8_t*, uint32_t)> makeFrameCallback(int ch);
    std::string expandCommand(const std::string& line);
    int sendCtrlCmd(const std::string& cmd_str);
    int createAllReceivers();
    void destroyAllReceivers();
    void workflowThreadFunc();
    bool isError(const std::string& resp);

private:
    std::string m_server_ip;
    std::string m_dev_tag;
    std::string m_save_dir;

    SrtController m_ctrl;
    std::vector<std::unique_ptr<SrtReceiver>> m_receivers;
    bool m_receiver_active[MAX_CHANNELS] = {false};

    std::atomic<bool> m_enable_save;
    std::chrono::steady_clock::time_point m_last_save_tp;

    std::atomic<bool> m_workflow_running{false};
    std::atomic<bool> m_workflow_finished{false};
    std::thread m_work_thread;

    std::atomic<int> m_recv_ch_cnt_{0}; // 周期内已保存通道计数
    const int m_total_ch = 2;           // 总两路
};

#endif