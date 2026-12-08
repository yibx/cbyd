#include "point_cloud_acquirer.h"
#include <chrono>
#include <iostream>
#include <memory>
#include <string>
#include <IncludeFile.h>
#include <pcl/io/pcd_io.h>
#include "system_state_manager.h"
#include "srt_capture_workflow.h"
#include "Logger.h" 
#include "file_clean.h"

#include <cstdio>
#include <sstream>

using SM = SystemStateManager;

using namespace std;
using namespace std::chrono;

#include "lidar_bg_diff.h"
#include <Eigen/Dense>
#include <pcl/common/transforms.h>

#define SLEEP_NO_LIDAR_DATA 3 // 获取雷达数据失败时的休眠时间（秒）
#define SLEEP_FRAME_ERROR 5 // 点云帧异常时的休眠时间（毫秒）
#define ENTER_LIDAR_TIMEOUT 2 // 雷达数据进入队列的超时时间（毫秒）
#define DELAY_GET_LIDAR 950 // 雷达数据获取间隔时间（毫秒）
#define DELAY_CHECK_LIDAR 10 // 雷达状态检查间隔次数（每次循环1秒，10次即10秒检查一次）

#define NTP_TO_UTC 2208988800000   //

// 初始化背景差分处理器，加载背景点云
bool PointCloudAcquirer::initLidarBgProcessor(LidarBgDiff& proc, int lidar_sel) {
    proc.setDistanceThreshold(monitor_cfg_.dist_threshold);
    proc.setStableFrameCount(monitor_cfg_.stable_frame_count);
    proc.setStableDistThreshold(monitor_cfg_.stable_dist_threshold);
    proc.setMinValidShipPoints(monitor_cfg_.min_valid_ship_points);

    if (lidar_sel == 0) {
        if (!proc.loadBackground(monitor_cfg_.lidarA_bg_pcd_path))
        {
            return false;
        }
    } else {
        if (!proc.loadBackground(monitor_cfg_.lidarB_bg_pcd_path))
        {
            return false;
        }
    }
    return true;
}
// 处理单帧点云，返回船舶监测结果
ShipMonitorResult PointCloudAcquirer::processOneLidarFrame(LidarBgDiff& proc,
                                       PointCloudT::Ptr raw_cloud,
                                       PointCloudT::Ptr ship_out) {
    ShipMonitorResult res = proc.monitorShip(
        raw_cloud,
        ship_out,
        monitor_cfg_.cluster_eps,
        monitor_cfg_.cluster_min_points
    );

    switch(res.status)
    {
    case ShipMonitorStatus::SHIP_LEAVE:
        break;
    case ShipMonitorStatus::SHIP_MOVING:
        break;
    case ShipMonitorStatus::SHIP_STABLE:
        break;
    }
    return res;
}

PointCloudAcquirer::PointCloudAcquirer(
    LockFreeRingQueue<RawPointCloud>* queueA,
    LockFreeRingQueue<RawPointCloud>* queueB
)
    : queueA_(queueA), queueB_(queueB)
{}

void PointCloudAcquirer::start() {
    if (is_running_) return;
    
    if (!loadLidarConfigs("../dev_config.yaml", lidarCfg_)){
        std::string err_msg = "配置加载失败，请检查dev_config.yaml文件";
        LOG_ERROR("ACQUIRER", err_msg);
        return;
    }
    if (!loadMonitorConfig("../monitor_config.yaml", monitor_cfg_)) {
        std::string err_msg = "监测配置加载失败，请检查monitor_config.yaml文件";
        LOG_ERROR("ACQUIRER", err_msg);
        return;
    }

    // SRT库全局初始化（全局仅需一次，多实例共享底层srt库）
    if (srt_startup() < 0) {
        LOG_ERROR("ACQUIRER", "SRT初始化失败");
        return;
    }
    srt_initialized_ = true;

    is_running_ = true;

    thread_radar1_ = std::thread(&PointCloudAcquirer::acquireRadar1Loop, this);
    //thread_radar2_ = std::thread(&PointCloudAcquirer::acquireRadar2Loop, this);

    //thread_camera1_ = std::thread(&PointCloudAcquirer::acquireCamera1Loop, this);
    //thread_camera2_ = std::thread(&PointCloudAcquirer::acquireCamera2Loop, this);
}

void PointCloudAcquirer::stop() {
    is_running_ = false;

    if (thread_radar1_.joinable()) thread_radar1_.join();
    //if (thread_radar2_.joinable()) thread_radar2_.join();

    //if (thread_camera1_.joinable()) thread_camera1_.join();
    //if (thread_camera2_.joinable()) thread_camera2_.join();
    if (srt_initialized_) {
        if (srt_cleanup() < 0) {
            LOG_ERROR("ACQUIRER", "SRT清理失败");
        }
        srt_initialized_ = false;
    }
}

// 读取PCD文件，成功返回点云智能指针，失败返回空指针
PointCloudT::Ptr loadPcdFile(const std::string& pcd_path) {
    PointCloudT::Ptr cloud(new PointCloudT);

    // 调用PCL读取接口
    int ret = pcl::io::loadPCDFile<PointT>(pcd_path, *cloud);
    if (ret == -1)
    {
        std::cerr << "读取PCD失败，文件路径：" << pcd_path << std::endl;
        return nullptr;
    }

    std::cout << "PCD读取成功，点云数量：" << cloud->size() << std::endl;
    return cloud;
}

bool pingIp(const std::string& ip, int timeout_sec = 2, int count = 2) {
    std::ostringstream cmd;
    // -W 超时，-c 发包数量；linux ping命令
    cmd << "ping -W " << timeout_sec << " -c " << count << " " << ip << " > /dev/null 2>&1";
    int ret = std::system(cmd.str().c_str());
    // system返回0代表执行成功 ping收到回复；非0代表超时/不可达
    return (ret == 0);
}

// ------------------------------
// 雷达 A 独立线程 → 写队列 A
// ------------------------------
void PointCloudAcquirer::acquireRadar1Loop() {
    std::string dev_info = "name:" + lidarCfg_.lidarA.name + ",ip:" + lidarCfg_.lidarA.lidar_ip + ",dev_port:" + std::to_string(lidarCfg_.lidarA.dev_port) + ",data_port:" + std::to_string(lidarCfg_.lidarA.data_port) + ",local_ip:" + lidarCfg_.lidarA.local_ip;
    LOG_INFO("ACQUIRER", dev_info);
    std::unique_ptr<GetLidarData> LidarDataA(new GetLidarData_LS());
    LidarDataA->setPortAndIP(lidarCfg_.lidarA.dev_port, lidarCfg_.lidarA.data_port, lidarCfg_.lidarA.local_ip);
    LidarDataA->LidarStart();

    // 线程内部
    if (lidarCfg_.ship_monitor) {
        if (!initLidarBgProcessor(bg_a_proc_, 0)) {
            LOG_WARN("ACQUIRER", "雷达A背景差分初始化失败，船舶监测关闭");
            lidarCfg_.ship_monitor = 0; 
        } 
    }
    //PointCloudT::Ptr cloud = loadPcdFile("/home/hz/CBYD/bg_berth/L_A_Lidar_bg.pcd");
    // 刚开始两帧删除，存在点云缺失的情况
    int remove_num = 0;
    auto last_base_update_tp_ = std::chrono::steady_clock::now();
    // 记录雷达状态
    LidarStateParam state;
    std::string info;
    bool lidar_running = false;
    int lidar_check_count = 0;
    bool lidar_first_check = true;
    int lidar_pkg_error_count = 0;

    while (is_running_) {
        // 五秒监测
        if (lidar_first_check || (lidar_check_count % DELAY_CHECK_LIDAR == 0)) {
            std::this_thread::sleep_for(std::chrono::seconds(SLEEP_NO_LIDAR_DATA));
        
            std::string lidar_ip = lidarCfg_.lidarA.lidar_ip;
            bool ping_ok = pingIp(lidar_ip, 2, 2);
        
            if (!ping_ok)
            {
                // ping不通，判定雷达离线
                std::string state_msg = lidarCfg_.lidarA.name + ",ip:" + lidar_ip + " ping不通，雷达判定离线";
                LOG_ERROR("ACQUIRER", state_msg);
                SM::instance().reportError(
                    ModuleType::ACQUIRER,
                    ErrorLevel::STATUS_ERROR,
                    state_msg
                );
                continue;
            }
            else
            {
                // ping通：网络层可达，再读取sdk状态（注意：sdk返回ok只是有旧缓存，不能代表业务正常）
                LidarStateParam state;
                std::string info;
                bool sdk_get_ok = LidarDataA->getLidarParamState(state, info);
            
                std::cout << "ping_ok:" << ping_ok << " sdk_get_ok:" << sdk_get_ok << std::endl;
            
                if (lidar_first_check || (lidar_running != sdk_get_ok))
                {
                    if(sdk_get_ok)
                    {
                        std::string state_msg = lidarCfg_.lidarA.name + ",ip:" + lidar_ip + " ping通，获取雷达状态缓存成功";
                        LOG_INFO("ACQUIRER", state_msg);
                        SM::instance().reportError(
                            ModuleType::ACQUIRER,
                            ErrorLevel::STATUS_OK,
                            state_msg
                        );
                    }
                    else
                    {
                        std::string state_msg = lidarCfg_.lidarA.name + ",ip:" + lidar_ip + " ping通，但尚未收到雷达设备包";
                        LOG_WARN("ACQUIRER", state_msg);
                        SM::instance().reportError(
                            ModuleType::ACQUIRER,
                            ErrorLevel::STATUS_OK,
                            state_msg
                        );
                    }
                }
                lidar_check_count = 0;
                lidar_running = sdk_get_ok;
            }
        
            lidar_first_check = false;
        }
        lidar_check_count++;

        
        // 数据包监测
        if (!LidarDataA->isFrameOK) {
            this_thread::sleep_for(seconds(SLEEP_NO_LIDAR_DATA));
            lidar_pkg_error_count++;
            std::string state_msg = lidarCfg_.lidarA.name + ",ip:" + lidarCfg_.lidarA.lidar_ip + "获取雷达数据包都是0，没有船舶停靠";
            LOG_ERROR("ACQUIRER", state_msg);
            if (lidar_pkg_error_count % DELAY_CHECK_LIDAR == 0) {
                lidar_first_check = true; // 触发状态检查
                lidar_pkg_error_count = 0;
            }
            continue;
        }
        lidar_pkg_error_count = 0;

        shared_ptr<vector<MuchLidarData>> temp;
        string info;
        if (!LidarDataA->getLidarPerFrameDate(temp, info) || !temp || temp->empty()) {
            this_thread::sleep_for(milliseconds(SLEEP_FRAME_ERROR));
            continue;
        }

	    if (remove_num < 2) {
	        remove_num++;
	        continue;
	    }

        uint64_t ts = temp->back().Mtimestamp_nsce / 1000000 - NTP_TO_UTC;
        PointCloudT::Ptr cloud(new PointCloudT);
        cloud->reserve(100000);

        for (auto& p : *temp) {
	#if 0
	    if ((p.Z > -0.4163) && (p.Z < 1) && (-0.634 * p.X + 0.773 * p.Y > 1.08) && (-0.634 * p.X + 0.773 * p.Y < 7.22) && (0.634 * p.Y + 0.773 * p.X > 0.7) && (0.634 * p.Y + 0.773 * p.X < 3.7))
        #endif
	    cloud->push_back(PointT(p.X, p.Y, p.Z));
        }


        PointCloudT::Ptr ship_out; 
        if (lidarCfg_.ship_monitor) {
            ship_out.reset(new PointCloudT); // 开启船舶监测才分配内存
            ship_out->reserve(cloud->size());
            // lidar_sel=0 代表雷达A，内部自动转换A的码头坐标
            ShipMonitorResult ship_status = processOneLidarFrame(bg_a_proc_, cloud, ship_out);
            // ship_status 可传递给上层业务/队列，这里仅打印
            std::string log_msg;
            if (ship_status.status == ShipMonitorStatus::SHIP_LEAVE) {
                log_msg = "[A] Ship left, points: " + std::to_string(ship_status.ship_point_count);
                LOG_INFO("ACQUIRER", log_msg);
                continue;
            } else if (ship_status.status == ShipMonitorStatus::SHIP_MOVING) {
                log_msg = "[A] Ship moving, center_x: " + std::to_string(ship_status.pose.center_x) +
                                  ", center_y: " + std::to_string(ship_status.pose.center_y);
                LOG_INFO("ACQUIRER", log_msg);
                continue;
            } else if (ship_status.status == ShipMonitorStatus::SHIP_STABLE) {
                log_msg = "[A] Ship stable, center_x: " + std::to_string(ship_status.pose.center_x) +
                                  ", center_y: " + std::to_string(ship_status.pose.center_y);
                LOG_INFO("ACQUIRER", log_msg);
            }
        }

        auto now_tp = std::chrono::steady_clock::now();
        double sec_f_diff = duration<double>(now_tp - last_base_update_tp_).count();
        if ((lidarCfg_.debug_save) && (sec_f_diff >= 5)) {
	    last_base_update_tp_ = now_tp;
            const std::string pcd_dir = "./pcd_debug";
            MakeDirLinux(pcd_dir);
            CleanOldPcdLinux(pcd_dir, lidarCfg_.save_min);

            std::string pcd_name = pcd_dir + "/lidarA_single_frame_" + std::to_string(ts) + ".pcd";
            pcl::io::savePCDFileBinary(pcd_name, *cloud);
            std::string log_msg = "Save one frame to: " + pcd_name;
            LOG_INFO("ACQUIRER", log_msg);

            if (lidarCfg_.ship_monitor && ship_out) {
                std::string pcd_name = pcd_dir + "/lidarA_split_frame_" + std::to_string(ts) + ".pcd";
                pcl::io::savePCDFileBinary(pcd_name, *ship_out);
                log_msg = "Save split frame to: " + pcd_name;
                LOG_INFO("ACQUIRER", log_msg);
            }
        }

        if (lidarCfg_.ship_monitor && ship_out) {
            while (!queueA_->enqueue({ lidarCfg_.lidarA.lidar_ip, "A", ts, ship_out }) && is_running_) {
                this_thread::sleep_for(milliseconds(ENTER_LIDAR_TIMEOUT));
            }
        } else {
            while (!queueA_->enqueue({ lidarCfg_.lidarA.lidar_ip, "A", ts, cloud }) && is_running_) {
                this_thread::sleep_for(milliseconds(ENTER_LIDAR_TIMEOUT));
            }
        }

        this_thread::sleep_for(milliseconds(DELAY_GET_LIDAR));
    }
    std::string exit_msg = "雷达A线程退出，name:" + lidarCfg_.lidarA.name + ",ip:" + lidarCfg_.lidarA.lidar_ip;
    LOG_INFO("ACQUIRER", exit_msg);
	LidarDataA->LidarStop();
}

// ------------------------------
// 雷达 B 独立线程 → 写队列 B
// ------------------------------
void PointCloudAcquirer::acquireRadar2Loop() {
    std::stringstream ss;
    ss << "name:" << lidarCfg_.lidarB.name
       << ",ip:" << lidarCfg_.lidarB.lidar_ip
       << ",dev_port:" << lidarCfg_.lidarB.dev_port
       << ",data_port:" << lidarCfg_.lidarB.data_port
       << ",local_ip:" << lidarCfg_.lidarB.local_ip
       << ",monitor:" << lidarCfg_.ship_monitor
       << ",save:" << lidarCfg_.debug_save;
    std::string dev_info = ss.str();

    LOG_INFO("ACQUIRER", dev_info);
    std::unique_ptr<GetLidarData> LidarDataB(new GetLidarData_LS());
    LidarDataB->setPortAndIP(lidarCfg_.lidarB.dev_port, lidarCfg_.lidarB.data_port, lidarCfg_.lidarB.local_ip);
    LidarDataB->LidarStart();

    if (lidarCfg_.ship_monitor) {
        if (!initLidarBgProcessor(bg_b_proc_, 1)) {
            LOG_ERROR("ACQUIRER", "雷达B背景差分初始化失败，船舶监测关闭");
            lidarCfg_.ship_monitor = 0; 
        } 
    }
    //PointCloudT::Ptr cloud = loadPcdFile("/home/hz/CBYD/bg_berth/L_B_Lidar_bg.pcd");

    int remove_num = 0;
    auto last_base_update_tp_ = std::chrono::steady_clock::now();

    // 记录雷达状态
    LidarStateParam state;
    std::string info;
    bool lidar_running = false;
    int lidar_check_count = 0;
    bool lidar_first_check = true;

    while (is_running_) {

        // 获取雷达状态
        lidar_running = LidarDataB->getLidarParamState(state, info);
	    // 五秒监测
        if (lidar_first_check || (lidar_check_count % DELAY_CHECK_LIDAR == 0)) {
            this_thread::sleep_for(seconds(SLEEP_NO_LIDAR_DATA));
            bool ok = LidarDataB->getLidarParamState(state, info);
            std::cout << "状态:" << lidar_running << " " << ok << std::endl;
            if (lidar_first_check || (lidar_running != ok)) {
                
                if(ok) {
                    std::string state_msg = lidarCfg_.lidarB.name + ",ip:" + lidarCfg_.lidarB.lidar_ip + "雷达状态正常";
                    LOG_INFO("ACQUIRER", state_msg);
                    SM::instance().reportError(
                        ModuleType::ACQUIRER,
                        ErrorLevel::STATUS_OK,
                        state_msg
                    );
                } else {
                    std::string state_msg = lidarCfg_.lidarB.name + ",ip:" + lidarCfg_.lidarB.lidar_ip + "雷达状态获取失败";
                    LOG_ERROR("ACQUIRER", state_msg);

                    SM::instance().reportError(
                        ModuleType::ACQUIRER,
                        ErrorLevel::STATUS_ERROR,
                       	state_msg
                    );
                    continue;
                }
            }
            lidar_running = ok;
            lidar_check_count = 0;
        }
        lidar_first_check = false;
        lidar_check_count++;

        shared_ptr<vector<MuchLidarData>> temp;
        string info;
        if (!LidarDataB->getLidarPerFrameDate(temp, info) || !temp || temp->empty()) {
            this_thread::sleep_for(milliseconds(SLEEP_FRAME_ERROR));
            continue;
        }

	    if (remove_num < 2) {
	        remove_num++;
            continue;
        }

        uint64_t ts = temp->back().Mtimestamp_nsce / 1000000 - NTP_TO_UTC;
        PointCloudT::Ptr cloud(new PointCloudT);
        cloud->reserve(100000);

        for (auto& p : *temp) {
	     if ((p.Z > -0.4448) && (p.Z < 1) && (-0.485 * p.X - 0.8745 * p.Y < -1.616) && (-0.485 * p.X - 0.8745 * p.Y > -7.716) && (-0.8745 * p.X + 0.485 * p.Y < 3.6865) && (-0.8745 * p.X + 0.485 * p.Y > 0.6865)) {
	     	cloud->push_back(PointT(p.X, p.Y, p.Z));
	     }
        }

        PointCloudT::Ptr ship_out; // 先空智能指针
        if (lidarCfg_.ship_monitor) {
            ship_out.reset(new PointCloudT); // 仅开启船舶监测才分配内存
            ship_out->reserve(cloud->size());
            ShipMonitorResult ship_status = processOneLidarFrame(bg_b_proc_, cloud, ship_out);
            std::string log_msg;
            if (ship_status.status == ShipMonitorStatus::SHIP_LEAVE) {
                log_msg = "[B] Ship left, points: " + std::to_string(ship_status.ship_point_count);
                LOG_INFO("ACQUIRER", log_msg);
                continue;
            } else if (ship_status.status == ShipMonitorStatus::SHIP_MOVING) {
                log_msg = "[B] Ship moving, center_x: " + std::to_string(ship_status.pose.center_x) + ", center_y: " + std::to_string(ship_status.pose.center_y);
                LOG_INFO("ACQUIRER", log_msg);
                continue;
            } else if (ship_status.status == ShipMonitorStatus::SHIP_STABLE) {
                log_msg = "[B] Ship stable, center_x: " + std::to_string(ship_status.pose.center_x) + ", center_y: " + std::to_string(ship_status.pose.center_y);
                LOG_INFO("ACQUIRER", log_msg);
            }
        }

        auto now_tp = std::chrono::steady_clock::now();
        double sec_f_diff = duration<double>(now_tp - last_base_update_tp_).count();
        if ((lidarCfg_.debug_save) && (sec_f_diff >= 3600)) {
	    last_base_update_tp_ = now_tp;
            const std::string pcd_dir = "./pcd_debug";
            MakeDirLinux(pcd_dir);
            CleanOldPcdLinux(pcd_dir, lidarCfg_.save_min);

            std::string pcd_name = pcd_dir + "/lidarB_single_frame_" + std::to_string(ts) + ".pcd";
            pcl::io::savePCDFileBinary(pcd_name, *cloud);
            std::string log_msg = "Save one frame to: " + pcd_name;
            LOG_INFO("ACQUIRER", log_msg);

            if (lidarCfg_.ship_monitor && ship_out) {
                pcd_name = pcd_dir + "/lidarB_split_frame_" + std::to_string(ts) + ".pcd";
                pcl::io::savePCDFileBinary(pcd_name, *ship_out);
                log_msg = "Save split frame to: " + pcd_name;
                LOG_INFO("ACQUIRER", log_msg);
            }
        }

        if (lidarCfg_.ship_monitor && ship_out) {
            while (!queueB_->enqueue({ lidarCfg_.lidarB.lidar_ip, "B", ts, ship_out }) && is_running_) {
                this_thread::sleep_for(milliseconds(ENTER_LIDAR_TIMEOUT));
            }
        } else {
            while (!queueB_->enqueue({ lidarCfg_.lidarB.lidar_ip, "B", ts, cloud }) && is_running_) {
                this_thread::sleep_for(milliseconds(ENTER_LIDAR_TIMEOUT));
            }
        }

        this_thread::sleep_for(milliseconds(DELAY_GET_LIDAR));
    }

    std::string exit_msg = "雷达B线程退出，name:" + lidarCfg_.lidarB.name + ",ip:" + lidarCfg_.lidarB.lidar_ip;
    LOG_INFO("ACQUIRER", exit_msg);
	LidarDataB->LidarStop();
}

void PointCloudAcquirer::acquireCamera1Loop() {
    std::stringstream ss;
    ss << "name:" << lidarCfg_.camA.name
       << ",ip:" << lidarCfg_.camA.dev_ip
       << ",dev_port:" << lidarCfg_.camA.dev_port
       << ",data_port:" << lidarCfg_.camA.data_port
       << ",local_ip:" << lidarCfg_.camA.local_ip
       << ",monitor:" << lidarCfg_.ship_monitor
       << ",save:" << lidarCfg_.debug_save;
    std::string dev_info = ss.str();

    LOG_INFO("ACQUIRER", dev_info);
    // 启动相机，子线程独立运行
    SrtCaptureWorkflow cam1(lidarCfg_.camA.dev_ip, lidarCfg_.camA.name);
    if (lidarCfg_.debug_save) {
    	cam1.enableSave(true);  
	string save_path = "./uyvy/" + lidarCfg_.camA.name + "/";
        MakeDirLinux(save_path);
    }

    bool started = false;

    while (is_running_) {
        if (!started) {
            started = cam1.startWorkflow();
	    
	    std::string info_msg = lidarCfg_.camA.name + ",ip:" + lidarCfg_.camA.dev_ip + "相机开始接收";
            LOG_INFO("ACQUIRER", info_msg);
            SM::instance().reportError(
                ModuleType::ACQUIRER,
                ErrorLevel::STATUS_OK,
                info_msg
            );
	    
            cam1.waitWorkflowDone();
            started = false;
        }

	// 发送状态
        if (!started) {
            std::string error_msg = lidarCfg_.camA.name + ",ip:" + lidarCfg_.camA.dev_ip + "相机接收异常";
            LOG_ERROR("ACQUIRER", error_msg);
            SM::instance().reportError(
                ModuleType::ACQUIRER,
                ErrorLevel::STATUS_ERROR,
                error_msg
            );
        }

        this_thread::sleep_for(seconds(5));
    }
    // Ctrl+C触发退出后，再停止、等待线程回收
    cam1.stopWorkflow();
    cam1.waitWorkflowDone(); 

}

void PointCloudAcquirer::acquireCamera2Loop() {
    std::stringstream ss;
    ss << "name:" << lidarCfg_.camB.name
       << ",ip:" << lidarCfg_.camB.dev_ip
       << ",dev_port:" << lidarCfg_.camB.dev_port
       << ",data_port:" << lidarCfg_.camB.data_port
       << ",local_ip:" << lidarCfg_.camB.local_ip
       << ",monitor:" << lidarCfg_.ship_monitor
       << ",save:" << lidarCfg_.debug_save;
    std::string dev_info = ss.str();

    LOG_INFO("ACQUIRER", dev_info);
    SrtCaptureWorkflow cam2(lidarCfg_.camB.dev_ip, lidarCfg_.camB.name);
    if (lidarCfg_.debug_save) {
	cam2.enableSave(true);
	string save_path = "./uyvy/" + lidarCfg_.camB.name + "/";
	MakeDirLinux(save_path);
    }

    bool started = false;
    while (is_running_) {
        if (!started) {
            started = cam2.startWorkflow();

	    std::string info_msg = lidarCfg_.camB.name + ",ip:" + lidarCfg_.camB.dev_ip + "相机开始接收";
            LOG_ERROR("ACQUIRER", info_msg);
            SM::instance().reportError(
                ModuleType::ACQUIRER,
                ErrorLevel::STATUS_OK,
                info_msg
            );


            cam2.waitWorkflowDone(); 
            started = false;
        }

	// 发送状态
        if (!started) {
            std::string error_msg = lidarCfg_.camB.name + ",ip:" + lidarCfg_.camB.dev_ip + "相机接收异常";
            LOG_ERROR("ACQUIRER", error_msg);
            SM::instance().reportError(
                ModuleType::ACQUIRER,
                ErrorLevel::STATUS_ERROR,
                error_msg
            );
        }


        this_thread::sleep_for(seconds(5));
    }
    // Ctrl+C触发退出后，再停止、等待线程回收
    cam2.stopWorkflow();
    cam2.waitWorkflowDone(); 
}
