#include "data_outputter.h"
#include <iostream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <cstring>

DataOutputter::DataOutputter(LockFreeRingQueue<SixDofResult>* q3)
    : queue3_(q3) {
}

void DataOutputter::start() {
    if (is_running_) return;
    SM::instance().setState(SystemState::RUNNING);
    is_running_ = true;
    thread_ = std::thread(&DataOutputter::outputLoop, this);
}

void DataOutputter::stop() {
    is_running_ = false;
    if (thread_.joinable())
        thread_.join();
    SM::instance().setState(SystemState::IDLE);
}

// 初始化列表为各有界队列传入对应容量
ConcreteDataOutputter::ConcreteDataOutputter(LockFreeRingQueue<SixDofResult>* q3)
    : DataOutputter(q3),
      db_task_queue_(QueueLimit::DB_MAX_QUEUE),
      solve_task_queue_(QueueLimit::SOLVE_MAX_QUEUE),
      mqtt_task_queue_(QueueLimit::MQTT_DATA_MAX_QUEUE),
      err_task_queue_(QueueLimit::MQTT_ERR_MAX_QUEUE)
{
    // 注册系统错误回调，仅投递错误任务不阻塞主线程
    SM::instance().setErrorPushCallback([this](const SystemError& err) {
        return pushRealTimeError(err);
    });
    SM::instance().setDatabaseWriteCallback([this](const SystemError& err) {
        return writeErrorToDatabase(err);
    });

    // 加载配置
    if (!loadMonitorConfig("../monitor_config.yaml", monitor_cfg_)) {
        std::string err_msg = "监测配置加载失败，请检查monitor_config.yaml文件";
        LOG_INFO("DATA_OUTPUT", err_msg);
        return;
    }

    // MQTT初始化
    MqttConfig cfg;
    cfg.host = monitor_cfg_.mqtt_cfg.host;
    cfg.port = monitor_cfg_.mqtt_cfg.port;
    cfg.username = monitor_cfg_.mqtt_cfg.username;
    cfg.password = monitor_cfg_.mqtt_cfg.password;
    cfg.default_topic = monitor_cfg_.mqtt_cfg.default_topic;
    cfg.qos = monitor_cfg_.mqtt_cfg.qos;
    cfg.reconnect_interval = monitor_cfg_.mqtt_cfg.reconnect_interval;

    mqtt_.setConnectionStatusCallback(std::bind(&ConcreteDataOutputter::connCallback, this, std::placeholders::_1));
    if (!mqtt_.init(cfg)) {
        LOG_ERROR("DATA_OUTPUT", "[Outputter FATAL] MQTT 客户端初始化失败");
        SM::instance().reportError(
            ModuleType::OUTPUTTER,
            ErrorLevel::STATUS_ERROR,
            "MQTT 客户端初始化失败"
        );
    } else {
        mqtt_.start();
    }

    // 启动三组独立工作线程
    worker_running_ = true;
    db_thread_ = std::thread(&ConcreteDataOutputter::dbWorkerLoop, this);
    solve_thread_ = std::thread(&ConcreteDataOutputter::solveWorkerLoop, this);
    mqtt_thread_ = std::thread(&ConcreteDataOutputter::mqttWorkerLoop, this);
}

ConcreteDataOutputter::~ConcreteDataOutputter() {
    stop();
}

void ConcreteDataOutputter::stop() {
    DataOutputter::stop();
    worker_running_ = false;
    // 唤醒所有等待线程
    task_cv_.notify_all();

    if (db_thread_.joinable()) db_thread_.join();
    if (solve_thread_.joinable()) solve_thread_.join();
    if (mqtt_thread_.joinable()) mqtt_thread_.join();

    mqtt_.stop();
}

void ConcreteDataOutputter::outputLoop() {
    while (is_running_) {
        try {
            if (SM::instance().getState() == SystemState::FATAL_ERROR) {
                LOG_ERROR("DATA_OUTPUT", "[Outputter] 系统致命错误，退出输出主线程");
                break;
            }

            SixDofResult r;
            // 队列出队；无数据时进入短暂等待
            if (queue3_->dequeue(r)) {
                writeToDatabase(r);
                pushRealTimeData(r);
            } else {
                std::unique_lock<std::mutex> lk(task_mtx_);
                task_cv_.wait_for(lk, std::chrono::milliseconds(50));
            }
        } catch (...) {
            LOG_ERROR("DATA_OUTPUT", "[Outputter outputLoop 主线程捕获未知异常，继续运行");
        }
    }
}

void ConcreteDataOutputter::connCallback(bool connected) {
    try {
        if (!connected) {
            SM::instance().reportError(
                ModuleType::OUTPUTTER,
                ErrorLevel::STATUS_WARNING,
                "MQTT 连接断开，自动重连中"
            );
            LOG_WARN("DATA_OUTPUT", "[MQTT CONN] MQTT 已断开，自动重连中");
        } else {
            LOG_INFO("DATA_OUTPUT", "[MQTT CONN] MQTT 已连接");
        }
    } catch (...) {
        LOG_ERROR("DATA_OUTPUT", "[MQTT connCallback 回调异常");
    }
}

Eigen::Matrix3f ConcreteDataOutputter::eulerXYZToRot(float rx, float ry, float rz) {
    Eigen::AngleAxisf ax(rx, Eigen::Vector3f::UnitX());
    Eigen::AngleAxisf ay(ry, Eigen::Vector3f::UnitY());
    Eigen::AngleAxisf az(rz, Eigen::Vector3f::UnitZ());
    return (az * ay * ax).matrix();
}

template<typename T>
bool ConcreteDataOutputter::enqueueWithDropOld(LockFreeRingQueue<T>& queue, const T& item, size_t max_size, const std::string& queue_name, bool is_low_prio)
{
    // 循环丢弃队首老旧数据，直到长度低于阈值
    size_t drop_cnt = 0;
    while (queue.size() >= max_size)
    {
        T trash;
        queue.dequeue(trash);
        drop_cnt++;
    }

    if (drop_cnt > 0)
    {
        std::string log = "队列[" + queue_name + "]溢出，丢弃老旧数据条数:" + std::to_string(drop_cnt);
        if (is_low_prio)
        {
            LOG_WARN("DATA_OUTPUT", log + "（低优先级告警包）");
        }
        else
        {
            LOG_ERROR("DATA_OUTPUT", log + "，存在内存溢出风险！");
            SM::instance().reportError(ModuleType::OUTPUTTER, ErrorLevel::STATUS_WARNING, log);
        }
    }

    bool ok = queue.enqueue(item);
    task_cv_.notify_one();
    return ok;
}

bool ConcreteDataOutputter::writeToDatabase(const SixDofResult& r) {
    DbShipData task;
    task.res = r;
    /*
    std::string log_msg = "入库任务：雷达ID=" + r.lidar_id + " 时间戳=" + std::to_string(r.timestamp) +
        " tx=" + std::to_string(r.tx) + " ty=" + std::to_string(r.ty) + " tz=" + std::to_string(r.tz) +
        " rx=" + std::to_string(r.rx) + " ry=" + std::to_string(r.ry) + " rz=" + std::to_string(r.rz) +
        " confidence=" + std::to_string(r.confidence);
    Logger::instance().info("[DB-INFO] " + log_msg);
    */
    //return enqueueWithDropOld(db_task_queue_, task, QueueLimit::DB_MAX_QUEUE, "DB任务队列", false);
    return true;
}

bool ConcreteDataOutputter::pushRealTimeData(const SixDofResult& r) {
    std::string log_msg = "实时数据投递：雷达ID=" + r.lidar_id + " 时间戳=" + std::to_string(r.timestamp) +
        " tx=" + std::to_string(r.tx) + " ty=" + std::to_string(r.ty) + " tz=" + std::to_string(r.tz) +
        " rx=" + std::to_string(r.rx) + " ry=" + std::to_string(r.ry) + " rz=" + std::to_string(r.rz) +
        " confidence=" + std::to_string(r.confidence);
    LOG_INFO("DATA_OUTPUT", log_msg);
    return enqueueWithDropOld(solve_task_queue_, r, QueueLimit::SOLVE_MAX_QUEUE, "船体解算队列", false);
}

bool ConcreteDataOutputter::pushRealTimeError(const SystemError& err) {
    DeviceErrMsg msg;
    msg.ip = ExtractIpByRegex(err.message);
    auto now = std::chrono::system_clock::now();
    std::time_t now_t = std::chrono::system_clock::to_time_t(now);
    std::tm tm_now = *std::localtime(&now_t);
    std::ostringstream time_ss;
    time_ss << std::put_time(&tm_now, "%Y-%m-%d %H:%M:%S");
    msg.time_str = time_ss.str();
    msg.err_code = static_cast<int>(err.level);

    // 错误告警为低优先级，溢出优先丢弃
    return enqueueWithDropOld(err_task_queue_, msg, QueueLimit::MQTT_ERR_MAX_QUEUE, "MQTT错误告警队列", true);
}

bool ConcreteDataOutputter::writeErrorToDatabase(const SystemError& err) {
    try {
        
    } catch (...) {}
    return true;
}

std::string ConcreteDataOutputter::ExtractIpByRegex(const std::string& msg) {
    try {
        std::regex ipv4_regex(R"((\d{1,3}\.){3}\d{1,3})");
        std::smatch match;
        if (std::regex_search(msg, match, ipv4_regex)) {
            return match.str();
        }
    } catch (...) {}
    return "";
}

void ConcreteDataOutputter::dbWorkerLoop() {
    LOG_INFO("DATA_OUTPUT", "[DB Worker] 入库线程启动");
    while (worker_running_) {
        try {
            DbShipData task;
            if (db_task_queue_.dequeue(task)) {
                // 真实数据库写入逻辑，阻塞仅影响本线程
                try {
                    // db.insert(task.res);
                } catch (...) {
                    SM::instance().reportError(ModuleType::OUTPUTTER, ErrorLevel::STATUS_ERROR, "数据库写入异常");
                }
            } else {
                std::unique_lock<std::mutex> lk(task_mtx_);
                task_cv_.wait_for(lk, std::chrono::milliseconds(50));
            }
        } catch (...) {
            // 任意异常捕获，线程不退出
            LOG_ERROR("DATA_OUTPUT", "[DB Worker] 线程捕获全局异常，继续循环消费任务");
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }
    LOG_INFO("DATA_OUTPUT", "[DB Worker] 入库线程退出");
}

// r.tx,ty,tz 平移；r.rx,ry,rz roll/pitch/yaw【弧度】
Eigen::Affine3d create_6dof_transform(double tx, double ty, double tz,
                                       double roll, double pitch, double yaw) {
    Eigen::Affine3d transform = Eigen::Affine3d::Identity();

    // 旋转顺序 Z(yaw) → Y(pitch) → X(roll) 船舶RPY
    transform.rotate(Eigen::AngleAxisd(yaw,   Eigen::Vector3d::UnitZ()));
    transform.rotate(Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()));
    transform.rotate(Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()));

    // 设置平移 surge sway heave
    transform.translation() << tx, ty, tz;

    return transform;
}

void transform_one_point(const Eigen::Affine3d& T,
                         double x_in, double y_in, double z_in,
                         double& x_out, double& y_out, double& z_out) {
    Eigen::Vector3d p_in(x_in, y_in, z_in);
    Eigen::Vector3d p_out = T * p_in;

    x_out = p_out(0);
    y_out = p_out(1);
    z_out = p_out(2);
}

std::string getSysTimeStr() {
    auto now = std::chrono::system_clock::now();

    // 取毫秒部分：自 epoch 起的毫秒数对 1000 取模，范围 0~999
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                  now.time_since_epoch()) % 1000;

    std::time_t t = std::chrono::system_clock::to_time_t(now);
    struct tm tm_buf;
    localtime_r(&t, &tm_buf);   // Linux/POSIX 参数顺序：(time_t*, tm*)

    char buf[32];
    // 先格式化到秒（注意用普通 ASCII 连字符 '-'）
    size_t len = strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", &tm_buf);
    // 再追加 3 位毫秒，%03d 自动补零，如 5ms -> ".005"
    snprintf(buf + len, sizeof(buf) - len, ".%03d",
             static_cast<int>(ms.count()));

    return std::string(buf);
}


void ConcreteDataOutputter::solveWorkerLoop() {
    LOG_INFO("DATA_OUTPUT", "[Solve Worker] 船体六自由度计算线程启动");
    // 船头点
    double hx_pre = monitor_cfg_.header_virtual_center.ship_virt_cx;
    double hy_pre = monitor_cfg_.header_virtual_center.ship_virt_cy;
    double hz_pre = monitor_cfg_.header_virtual_center.ship_virt_cz;

    double hx_now = 0.0;
    double hy_now = 0.0;
    double hz_now = 0.0;


    // 船尾点
    double ex_pre = monitor_cfg_.tail_virtual_center.ship_virt_cx;
    double ey_pre = monitor_cfg_.tail_virtual_center.ship_virt_cy;
    double ez_pre = monitor_cfg_.tail_virtual_center.ship_virt_cz;

    double ex_now = 0.0;
    double ey_now = 0.0;
    double ez_now = 0.0;

    while (worker_running_) {
        try {
            SixDofResult r;
            if (solve_task_queue_.dequeue(r)) {

                // 计算加速度
                float bX = 0, bY = 0, bZ = 0;
                float sX = 0, sY = 0, sZ = 0;

                // 组装MQTT数据包，投递到MQTT发送线程（高优先级，不标记低优）
                MqttShipData mqtt_pkg;
                mqtt_pkg.berth_id = monitor_cfg_.mqtt_cfg.berth_id;
                mqtt_pkg.lidar_ip = r.lidar_ip;

		// 江苏LNG没有进行校时，使用系统时间
#if 0
                std::time_t now_t = r.timestamp / 1000;
                std::tm tm_now = *std::localtime(&now_t);
                std::ostringstream time_ss;
                time_ss << std::put_time(&tm_now, "%Y-%m-%d %H:%M:%S");
                mqtt_pkg.time_str = time_ss.str();
#endif
		mqtt_pkg.time_str = getSysTimeStr();
                mqtt_pkg.surge = r.tx;
                mqtt_pkg.sway = r.ty;
                mqtt_pkg.heave = r.tz;
                mqtt_pkg.roll = r.rx;
                mqtt_pkg.pitch = r.ry;
                mqtt_pkg.yaw = r.rz;

		Eigen::Affine3d T = create_6dof_transform(r.tx, r.ty, r.tz, r.rx * M_PI / 180.0 , r.ry * M_PI / 180.0, r.rz * M_PI / 180.0);
		// 船头指定点转换
		transform_one_point(T, hx_pre, hy_pre, hz_pre, hx_now, hy_now, hz_now);
		// 船尾指定点
                transform_one_point(T, ex_pre, ey_pre, ez_pre, ex_now, ey_now, ez_now);

                mqtt_pkg.bX = hx_now - hx_pre;
                mqtt_pkg.bY = hy_now - hy_pre;
                mqtt_pkg.bZ = hz_now - hz_pre;
                mqtt_pkg.sX = ex_now - ex_pre;
                mqtt_pkg.sY = ey_now - ey_pre;
                mqtt_pkg.sZ = ez_now - ez_pre;

		hx_pre = hx_now;
                hy_pre = hy_now;
                hz_pre = hz_now;

		ex_pre = ex_now;
                ey_pre = ey_now;
                ez_pre = ez_now;

                enqueueWithDropOld(mqtt_task_queue_, mqtt_pkg, QueueLimit::MQTT_DATA_MAX_QUEUE, "MQTT业务数据队列", false);
            } else {
                std::unique_lock<std::mutex> lk(task_mtx_);
                task_cv_.wait_for(lk, std::chrono::milliseconds(50));
            }
        } catch (...) {
            LOG_ERROR("DATA_OUTPUT", "[Solve Worker] 线程捕获全局异常，继续循环消费任务");
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }
    LOG_INFO("DATA_OUTPUT", "[Solve Worker] 船体解算线程退出");
}

void ConcreteDataOutputter::mqttWorkerLoop() {
    LOG_INFO("DATA_OUTPUT", "[MQTT Worker] 推送线程启动");
    while (worker_running_) {
        try {
            bool has_task = false;
            // 优先处理正常六自由度数据
            MqttShipData pkg;
            if (mqtt_task_queue_.dequeue(pkg)) {
                has_task = true;
                try {
                    if (mqtt_.isConnected()) {
                        std::string json = mqtt_.buildJson(
                            pkg.berth_id, pkg.lidar_ip, pkg.time_str,
                            pkg.sway, pkg.surge, pkg.heave,
                            pkg.roll, pkg.pitch, pkg.yaw,
                            pkg.bX, pkg.bY, pkg.bZ,
                            pkg.sX, pkg.sY, pkg.sZ
                        );
                        std::string log_msg = "MQTT推送数据包: " + json;
                        LOG_INFO("DATA_OUTPUT", log_msg);
                        mqtt_.publish(json, monitor_cfg_.mqtt_cfg.default_topic);
                    } else {
                        LOG_WARN("DATA_OUTPUT", "[MQTT Worker] MQTT未连接，数据包丢弃");
                    }
                } catch (...) {
                    SM::instance().reportError(ModuleType::OUTPUTTER, ErrorLevel::STATUS_WARNING, "MQTT业务数据组装/发送异常");
                    LOG_ERROR("DATA_OUTPUT", "[MQTT Worker] 线程捕获全局异常，继续循环消费任务");
                }
            }

            // 处理设备错误上报
            DeviceErrMsg err_msg;
            if (err_task_queue_.dequeue(err_msg)) {
                has_task = true;
                try {
                    if (mqtt_.isConnected()) {
                        std::string statusJson = mqtt_.buildDeviceStatusJson(pkg.berth_id, err_msg.ip, err_msg.time_str, err_msg.err_code);
                        LOG_INFO("DATA_OUTPUT", statusJson);
                        mqtt_.publish(statusJson, monitor_cfg_.mqtt_cfg.dev_status_topic);
                    }
                } catch (...) {
                    LOG_WARN("DATA_OUTPUT", "[MQTT Worker] 错误消息推送异常");
                }
            }

            if (!has_task) {
                std::unique_lock<std::mutex> lk(task_mtx_);
                task_cv_.wait_for(lk, std::chrono::milliseconds(50));
            }
        } catch (...) {
            LOG_ERROR("DATA_OUTPUT", "[MQTT Worker] 线程捕获全局异常，继续循环消费任务");
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }
    LOG_INFO("DATA_OUTPUT", "[MQTT Worker] 推送线程退出");
}
