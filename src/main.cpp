#include "point_cloud_acquirer.h"
#include "point_cloud_fuser.h"
#include "six_dof_calculator.h"
#include "data_outputter.h"
#include <chrono>
#include <csignal>
#include <Logger.h>
#include "version.h"
volatile std::sig_atomic_t stop_requested = 0;

// 信号处理函数
void sigint_handler(int) {
    stop_requested = 1;
}

int main(int argc, char* argv[]) {
    // 查询版本指令：./cbyd --version
    if (argc >= 2 && std::string(argv[1]) == "--version")
    {
        std::cout << "Software Version: " << SW_VERSION_STR << std::endl;
        std::cout << "Build Time: " << SW_BUILD_TIME << std::endl;
        return 0;
    }
    // 注册信号处理
    signal(SIGINT, sigint_handler);
    // 初始化日志
    IndustrialLogger::Instance()->Init("./logs/app", 10*1024*1024, 300, 8192);
    IndustrialLogger::Instance()->SetLogLevel(spdlog::level::debug);

    std::string ver = std::string("Software Version: ") + SW_VERSION_STR;
    LOG_INFO("MAIN", ver);

    std::string build_time = std::string("Build Time: ") + SW_BUILD_TIME;
    LOG_INFO("MAIN", build_time);

    LockFreeRingQueue<RawPointCloud> rq_cloudA(100);
    LockFreeRingQueue<RawPointCloud> rq_cloudB(100);
    LockFreeRingQueue<FusedPointCloud> rq_fuse_cloud(100);
    LockFreeRingQueue<SixDofResult> rq_six_dof(100);

    PointCloudAcquirer acquirer(&rq_cloudA, &rq_cloudB);
    PointCloudFuser fuser(&rq_cloudA, &rq_cloudB, &rq_fuse_cloud);
    SixDofCalculator calc(&rq_fuse_cloud, &rq_six_dof);
    ConcreteDataOutputter output(&rq_six_dof);

    acquirer.start();
    fuser.start();
    calc.start();
    output.start();

    // Keep running until Ctrl+C requests shutdown.
    while (!stop_requested) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    std::cout << "\nReceived Ctrl+C, stopping threads..." << std::endl;

    // Stop producers before their consumers so downstream workers can finish.
    acquirer.stop();
    fuser.stop();
    calc.stop();
    output.stop();

    LOG_INFO("MAIN", "All threads stopped, exiting");
    IndustrialLogger::Instance()->Flush();
    IndustrialLogger::Instance()->Shutdown();

    return 0;
}
