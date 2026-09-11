#include "point_cloud_acquirer.h"
#include <chrono>
#include <iostream>
#include <string>
#include <IncludeFile.h>
#include <pcl/io/pcd_io.h>
#include "system_state_manager.h"
#include "srt_capture_workflow.h"
#include "Logger.h" 
#include "file_clean.h"


using SM = SystemStateManager;

using namespace std;
using namespace std::chrono;

#include "lidar_bg_diff.h"
#include <Eigen/Dense>
#include <pcl/common/transforms.h>

#define SLEEP_NO_LIDAR_DATA 5000 // 获取雷达数据失败时的休眠时间（毫秒）
#define SLEEP_FRAME_ERROR 5 // 点云帧异常时的休眠时间（毫秒）
#define ENTER_LIDAR_TIMEOUT 2 // 雷达数据进入队列的超时时间（毫秒）
#define DELAY_GET_LIDAR 950 // 雷达数据获取间隔时间（毫秒）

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
    srt_startup();

    if (is_running_) return;
    is_running_ = true;

    thread_radar1_ = std::thread(&PointCloudAcquirer::acquireRadar1Loop, this);
    //thread_radar2_ = std::thread(&PointCloudAcquirer::acquireRadar2Loop, this);

    thread_camera1_ = std::thread(&PointCloudAcquirer::acquireCamera1Loop, this);
    //thread_camera2_ = std::thread(&PointCloudAcquirer::acquireCamera2Loop, this);
}

void PointCloudAcquirer::stop() {
    is_running_ = false;

    if (thread_radar1_.joinable()) thread_radar1_.join();
    //if (thread_radar2_.joinable()) thread_radar2_.join();

    if (thread_camera1_.joinable()) thread_camera1_.join();
    //if (thread_camera2_.joinable()) thread_camera2_.join();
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

// ------------------------------
// 雷达 A 独立线程 → 写队列 A
// ------------------------------
void PointCloudAcquirer::acquireRadar1Loop() {
    std::string dev_info = "name:" + lidarCfg_.lidarA.name + ",ip:" + lidarCfg_.lidarA.lidar_ip + ",dev_port:" + std::to_string(lidarCfg_.lidarA.dev_port) + ",data_port:" + std::to_string(lidarCfg_.lidarA.data_port) + ",local_ip:" + lidarCfg_.lidarA.local_ip;
    LOG_INFO("ACQUIRER", dev_info);
    GetLidarData* LidarDataA = new GetLidarData_LS();
    LidarDataA->setPortAndIP(lidarCfg_.lidarA.dev_port, lidarCfg_.lidarA.data_port, lidarCfg_.lidarA.local_ip);
    LidarDataA->LidarStart();

    // 线程内部
    if (lidarCfg_.ship_monitor) {
        if (!initLidarBgProcessor(bg_a_proc_, 0)) {
            LOG_WARN("ACQUIRER", "雷达A背景差分初始化失败，船舶监测关闭");
            lidarCfg_.ship_monitor = 0; 
        } 
    } else {
        ShipStaticDetector::Config cfg;
        cfg.pos_threshold_m = 0.05;         // 5cm
        cfg.min_roi_point_num = 10;         // ROI最少10个点
        cfg.consecutive_frame_count = 5;    // 需要连续5次相邻帧差值达标（6帧数据）
        cfg.static_hold_sec = 2.0;          // 防抖时间窗：满足帧条件后，持续稳定2s，判定船舶静止
        ship_detector_a_ = std::make_shared<ShipStaticDetector>(cfg);
    }
    //PointCloudT::Ptr cloud = loadPcdFile("/home/hz/CBYD/bg_berth/L_A_Lidar_bg.pcd");
    // 刚开始两帧删除，存在点云缺失的情况
    int remove_num = 0;
    // 在线状态
    bool isonline = false;
    auto last_base_update_tp_ = std::chrono::steady_clock::now();
    
    while (is_running_) {
	// 五秒超时重新读取
        if (!LidarDataA->isFrameOK) {
            this_thread::sleep_for(milliseconds(SLEEP_NO_LIDAR_DATA));
            std::string err_msg = lidarCfg_.lidarA.name + ",ip:" + lidarCfg_.lidarA.lidar_ip + "点云接收超时";
            LOG_ERROR("ACQUIRER", err_msg);
            SM::instance().reportError(
                ModuleType::ACQUIRER,
                ErrorLevel::STATUS_ERROR,
               	err_msg
            );
	    isonline = false;
            continue;
        }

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
	// 发送正常状态
	if (!isonline) {
	    std::string info_msg = lidarCfg_.lidarA.name + ",ip:" + lidarCfg_.lidarA.lidar_ip + "点云接收正常";
            LOG_ERROR("ACQUIRER", info_msg);
            SM::instance().reportError(
                ModuleType::ACQUIRER,
                ErrorLevel::STATUS_OK,
                info_msg
            );
	    isonline = true;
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
        } else {
            ship_out.reset(new PointCloudT); 
            ship_out->reserve(cloud->size());
            auto state = ship_detector_a_->processFrame(cloud, ship_out, ts);
            if(!ship_detector_a_->isShipStatic())
            {
                continue;
            }
        }

        auto now_tp = std::chrono::steady_clock::now();
        double sec_f_diff = duration<double>(now_tp - last_base_update_tp_).count();
        if ((lidarCfg_.debug_save) && (sec_f_diff >= 3600)) {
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
        // 入队
        while (!queueA_->enqueue({ lidarCfg_.lidarA.lidar_ip, "A", ts, ship_out }) && is_running_) {
            this_thread::sleep_for(milliseconds(ENTER_LIDAR_TIMEOUT));
        }

        this_thread::sleep_for(milliseconds(DELAY_GET_LIDAR));
    }
    std::string exit_msg = "雷达A线程退出，name:" + lidarCfg_.lidarA.name + ",ip:" + lidarCfg_.lidarA.lidar_ip;
    LOG_INFO("ACQUIRER", exit_msg);

    if (LidarDataA) {
    	delete LidarDataA;
    }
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
    GetLidarData* LidarDataB = new GetLidarData_LS();
    LidarDataB->setPortAndIP(lidarCfg_.lidarB.dev_port, lidarCfg_.lidarB.data_port, lidarCfg_.lidarB.local_ip);
    LidarDataB->LidarStart();

    if (lidarCfg_.ship_monitor) {
        if (!initLidarBgProcessor(bg_b_proc_, 1)) {
            LOG_ERROR("ACQUIRER", "雷达B背景差分初始化失败，船舶监测关闭");
            lidarCfg_.ship_monitor = 0; 
        } 
    } else {
        ShipStaticDetector::Config cfg;
        cfg.pos_threshold_m = 0.05;         // 5cm
        cfg.min_roi_point_num = 10;         // ROI最少10个点
        cfg.consecutive_frame_count = 5;    // 需要连续5次相邻帧差值达标（6帧数据）
        cfg.static_hold_sec = 2.0;          // 防抖时间窗：满足帧条件后，持续稳定2s，判定船舶静止
        ship_detector_b_ = std::make_shared<ShipStaticDetector>(cfg);
    }
    //PointCloudT::Ptr cloud = loadPcdFile("/home/hz/CBYD/bg_berth/L_B_Lidar_bg.pcd");

    int remove_num = 0;
    bool isonline = false;
    auto last_base_update_tp_ = std::chrono::steady_clock::now();
    while (is_running_) {

        if (!LidarDataB->isFrameOK) {
            this_thread::sleep_for(milliseconds(SLEEP_NO_LIDAR_DATA));
            std::string err_msg = lidarCfg_.lidarB.name + ",ip:" + lidarCfg_.lidarB.lidar_ip + "点云接收超时";
            LOG_ERROR("ACQUIRER", err_msg);
            SM::instance().reportError(
                ModuleType::ACQUIRER,
                ErrorLevel::STATUS_ERROR,
                err_msg
            );
	        isonline = false;
            continue;
        }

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

	// 发送正常状态
        if (!isonline) {
            std::string info_msg = lidarCfg_.lidarB.name + ",ip:" + lidarCfg_.lidarB.lidar_ip + "点云接收正常";
            LOG_ERROR("ACQUIRER", info_msg);
            SM::instance().reportError(
                ModuleType::ACQUIRER,
                ErrorLevel::STATUS_OK,
                info_msg
            );
            isonline = true;
        }

        uint64_t ts = temp->back().Mtimestamp_nsce / 1000000 - NTP_TO_UTC;
        PointCloudT::Ptr cloud(new PointCloudT);
        cloud->reserve(100000);

        for (auto& p : *temp) {
        #if 0
	        if ((p.Z > -0.4448) && (p.Z < 1) && (-0.485 * p.X - 0.8745 * p.Y < -1.616) && (-0.485 * p.X - 0.8745 * p.Y > -7.716) && (-0.8745 * p.X + 0.485 * p.Y < 3.6865) && (-0.8745 * p.X + 0.485 * p.Y > 0.6865)) {
	        	cloud->push_back(PointT(p.X, p.Y, p.Z));
	        }
        #endif
            cloud->push_back(PointT(p.X, p.Y, p.Z));
        }

        PointCloudT::Ptr ship_out;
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
        } else {
            ship_out.reset(new PointCloudT); 
            ship_out->reserve(cloud->size());
            auto state = ship_detector_b_->processFrame(cloud, ship_out, ts);
            if(!ship_detector_b_->isShipStatic())
            {
                continue;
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
        // 入队
        while (!queueB_->enqueue({ lidarCfg_.lidarB.lidar_ip, "B", ts, ship_out }) && is_running_) {
            this_thread::sleep_for(milliseconds(ENTER_LIDAR_TIMEOUT));
        }
        
        this_thread::sleep_for(milliseconds(DELAY_GET_LIDAR));
    }

    std::string exit_msg = "雷达B线程退出，name:" + lidarCfg_.lidarB.name + ",ip:" + lidarCfg_.lidarB.lidar_ip;
    LOG_INFO("ACQUIRER", exit_msg);

    if (LidarDataB) {
    	delete LidarDataB;
    }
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
            LOG_ERROR("ACQUIRER", info_msg);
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
