#include "industrial_mqtt_client.h"
#include <sstream>
#include <iomanip>
#include <cstring>
#include <algorithm>
#include "rapidjson/document.h"
#include "rapidjson/writer.h"
#include "rapidjson/stringbuffer.h"

using namespace rapidjson;
using namespace nlohmann;

// 自定义Writer，全局强制所有double输出2位小数
template<typename OutputStream>
class TwoDecimalWriter : public Writer<OutputStream> {
public:
    using Base = Writer<OutputStream>;
    explicit TwoDecimalWriter(OutputStream& os) : Base(os) {}

    bool Double(double d)
    {
        std::stringstream ss;
        ss << std::fixed << std::setprecision(2) << d;
        std::string numStr = ss.str();
        return Base::String(numStr.c_str(), numStr.size());
    }
};

// 数值四舍五入保留2位小数
static double keep2(float val) {
    return std::round(val * 100.0) / 100.0;
}

static std::string formatFloat(float value, int precision) {
    std::stringstream ss;
    ss << std::fixed << std::setprecision(precision) << value;
    return ss.str();
}

IndustrialMqttClient::IndustrialMqttClient()
{
}

IndustrialMqttClient::~IndustrialMqttClient()
{
    // 修复核心1：先标记退出，等待线程完全结束，再释放socket资源
    thread_exit_ = true;
    is_running_ = false;

    if (mqtt_thread_.joinable())
    {
        mqtt_thread_.join();
    }

    // 线程彻底退出后，安全释放mqtt客户端句柄
    std::lock_guard<std::mutex> lock(mqtt_mutex_);
    if (mqtt_cli_ != nullptr)
    {
        mqtt_client_disconnect(mqtt_cli_);
        mqtt_client_stop(mqtt_cli_);
        mqtt_client_free(mqtt_cli_);
        mqtt_cli_ = nullptr;
    }
}

bool IndustrialMqttClient::init(const MqttConfig& config)
{
    if (is_running_.load())
    {
        return false;
    }
    config_ = config;
    if (config_.client_id.empty())
    {
        config_.client_id = generateClientId();
    }
    return true;
}

bool IndustrialMqttClient::start()
{
    std::lock_guard<std::mutex> lock(mqtt_mutex_);
    if (is_running_.load())
    {
        return true;
    }

    thread_exit_ = false;
    is_running_  = true;
    reconnect_attempts_ = 0;

    if (mqtt_thread_.joinable())
    {
        mqtt_thread_.join();
    }
    mqtt_thread_ = std::thread(&IndustrialMqttClient::mqttWorkThread, this);
    return true;
}

void IndustrialMqttClient::stop()
{
    std::lock_guard<std::mutex> lock(mqtt_mutex_);
    if (!is_running_.load())
        return;

    thread_exit_ = true;
    is_running_  = false;

    // 修复核心2：仅下发断开指令，不执行free，避免和工作线程并发释放socket
    if (mqtt_cli_ != nullptr)
    {
        mqtt_client_disconnect(mqtt_cli_);
        mqtt_client_stop(mqtt_cli_);
    }

    is_connected_ = false;
    if (conn_callback_)
    {
        conn_callback_(false);
    }
}

void IndustrialMqttClient::mqttWorkThread()
{
    while (!thread_exit_.load())
    {
        mqtt_client_t* new_cli = nullptr;
        {
            std::lock_guard<std::mutex> lock(mqtt_mutex_);
            new_cli = mqtt_client_new(nullptr);
            mqtt_cli_ = new_cli;
        }

        if (!new_cli)
        {
            reconnect();
            continue;
        }

        // 配置MQTT客户端参数
        mqtt_client_set_id(new_cli, config_.client_id.c_str());
        new_cli->keepalive = config_.keepalive;
        mqtt_client_set_auth(new_cli, config_.username.c_str(), config_.password.c_str());

        // 遗嘱消息
        mqtt_message_t will_msg{};
        std::string will_topic = config_.default_topic + "/will";
        will_msg.topic  = will_topic.c_str();
        will_msg.payload = "Client offline";
        will_msg.qos = config_.qos;
        mqtt_client_set_will(new_cli, &will_msg);

        mqtt_client_set_callback(new_cli, onMqttEvent);
        mqtt_client_set_userdata(new_cli, this);

        // 连接Broker
        int ret = mqtt_client_connect(new_cli, config_.host.c_str(), config_.port, config_.enable_ssl);
        if (ret != 0)
        {
            // 连接失败安全释放
            {
                std::lock_guard<std::mutex> lock(mqtt_mutex_);
                if (mqtt_cli_ == new_cli)
                {
                    mqtt_client_free(mqtt_cli_);
                    mqtt_cli_ = nullptr;
                }
            }
            reconnect();
            continue;
        }

        // 阻塞事件循环
        mqtt_client_run(new_cli);

        // 连接断开，释放当前客户端句柄
        {
            std::lock_guard<std::mutex> lock(mqtt_mutex_);
            if (mqtt_cli_ == new_cli)
            {
                mqtt_client_disconnect(mqtt_cli_);
                mqtt_client_stop(mqtt_cli_);
                mqtt_client_free(mqtt_cli_);
                mqtt_cli_ = nullptr;
            }
        }

        is_connected_ = false;
        if (thread_exit_.load())
            break;

        reconnect();
    }
}

int IndustrialMqttClient::publish(const std::string& payload, const std::string& topic)
{
    if (!is_connected_.load())
    {
        return -1;
    }
    std::string target_topic = topic.empty() ? config_.default_topic : topic;
    return publishInternal(payload.c_str(), target_topic);
}

int IndustrialMqttClient::publishInternal(const char* payload, const std::string& topic)
{
    // 修复核心3：缩小锁范围，仅临时拷贝cli指针，不长期持有锁阻塞重连
    mqtt_client_t* cli_tmp = nullptr;
    {
        std::lock_guard<std::mutex> lock(mqtt_mutex_);
        cli_tmp = mqtt_cli_;
    }
    if (!cli_tmp)
    {
        return -2;
    }

    mqtt_message_t msg{};
    msg.topic       = topic.c_str();
    msg.topic_len   = topic.size();
    msg.payload     = payload;
    msg.payload_len = strlen(payload);
    msg.qos         = config_.qos;
    msg.retain      = 0;

    int mid = mqtt_client_publish(cli_tmp, &msg);
    if (mid <= 0)
    {
        return mid;
    }
    return 0;
}

void IndustrialMqttClient::onMqttEvent(mqtt_client_t* cli, int type)
{
    IndustrialMqttClient* client = static_cast<IndustrialMqttClient*>(mqtt_client_get_userdata(cli));
    if (!client) return;

    switch (type)
    {
        case MQTT_TYPE_CONNACK:
            client->is_connected_ = true;
            client->reconnect_attempts_ = 0;
            std::cout << "[MQTT] Connected to broker" << std::endl;
            if (client->conn_callback_) client->conn_callback_(true);
            break;
        case MQTT_TYPE_DISCONNECT:
            client->is_connected_ = false;
            std::cout << "[MQTT] Disconnected from broker" << std::endl;
            if (client->conn_callback_) client->conn_callback_(false);
            break;
        case MQTT_TYPE_PUBACK:
            break;
        default:
            break;
    }
}

void IndustrialMqttClient::reconnect()
{
    if (config_.max_reconnect_attempts > 0 && reconnect_attempts_.load() >= config_.max_reconnect_attempts)
    {
        stop();
        return;
    }
    reconnect_attempts_++;

    // 修复核心4：指数退避重连，减少高频创建socket
    int sleep_sec = std::min((1 << reconnect_attempts_.load()), 30);
    std::this_thread::sleep_for(std::chrono::seconds(sleep_sec));
}

std::string IndustrialMqttClient::generateClientId()
{
    // 修复核心5：线程安全随机数，避免多实例clientId重复被broker踢断
    static std::mt19937 rng(hv_getpid() + std::random_device{}());
    std::uniform_int_distribution<int> dist(0, 999999);

    std::stringstream ss;
    ss << "mqtt_rabbit_" << hv_getpid() << "_" << dist(rng);
    return ss.str();
}

void IndustrialMqttClient::setConnectionStatusCallback(const ConnectionStatusCallback& callback)
{
    conn_callback_ = callback;
}

std::string IndustrialMqttClient::buildJson(
    const std::string berthId, const std::string& deviceIp,
    const std::string& timestamp,
    float shipSway, float shipSurge, float shipHeave,
    float shipRoll, float shipPitch, float shipYaw,
    float bowX, float bowY, float bowZ,
    float sternX, float sternY, float sternZ
)
{
    Document doc;
    doc.SetObject();
    Document::AllocatorType& alloc = doc.GetAllocator();

    doc.AddMember("berthId", StringRef(berthId.c_str()), alloc);

    Value deviceArr(kArrayType);
    deviceArr.PushBack(StringRef(deviceIp.c_str()), alloc);
    doc.AddMember("deviceIp", deviceArr, alloc);


    //doc.AddMember("deviceIp", StringRef(deviceIp.c_str()), alloc);
    doc.AddMember("timestamp", StringRef(timestamp.c_str()), alloc);

    doc.AddMember("shipSway", keep2(shipSway), alloc);
    doc.AddMember("shipSurge", keep2(shipSurge), alloc);
    doc.AddMember("shipHeave", keep2(shipHeave), alloc);
    doc.AddMember("shipRoll", keep2(shipRoll), alloc);
    doc.AddMember("shipPitch", keep2(shipPitch), alloc);
    doc.AddMember("shipYaw", keep2(shipYaw), alloc);

    Value bowArr(kArrayType);
    bowArr.PushBack(keep2(bowX), alloc);
    bowArr.PushBack(keep2(bowY), alloc);
    bowArr.PushBack(keep2(bowZ), alloc);
    doc.AddMember("bowAcceleration", bowArr, alloc);

    Value sternArr(kArrayType);
    sternArr.PushBack(keep2(sternX), alloc);
    sternArr.PushBack(keep2(sternY), alloc);
    sternArr.PushBack(keep2(sternZ), alloc);
    doc.AddMember("sternAcceleration", sternArr, alloc);

    StringBuffer buf;
    TwoDecimalWriter<StringBuffer> writer(buf);
    doc.Accept(writer);
    return std::string(buf.GetString());
}

std::string IndustrialMqttClient::buildDeviceStatusJson(
    const std::string& deviceIp,
    const std::string& timestamp,
    int deviceStatus
)
{
    json j;
    j["deviceIp"]     = deviceIp;
    j["deviceStatus"] = deviceStatus;
    j["timestamp"]    = timestamp;
    return j.dump(4);
}
