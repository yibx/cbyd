#ifndef SHIP_STATIC_DETECTOR_H
#define SHIP_STATIC_DETECTOR_H

#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <cmath>

using PointT = pcl::PointXYZ;

struct FrameMean
{
    double mx;
    double my;
    double mz;
};

class ShipStaticDetector
{
public:
    // 配置参数，构造初始化，支持外部修改
    struct Config
    {
        double pos_threshold_m;        // 位置变化阈值 0.05 =5cm
        int min_roi_point_num;         // ROI最少有效点数
        int consecutive_frame_count;   // 需要连续相邻帧差值达标次数
        double static_hold_sec;        // 防抖时间窗：满足帧条件后，持续保持N秒才判定静止
    };

    enum DetectorState
    {
        STATE_IDLE,        // 空闲：不满足连续帧条件，船舶移动
        STATE_TRIGGING,    // 触发中：帧条件已满足，正在等待时间防抖
        STATE_STATIC       // 静止：满足帧条件 + 稳定超过N秒
    };

public:
    explicit ShipStaticDetector(const Config& cfg);

    /**
     * 每一帧调用入口
     * cloud_in 原始点云temp
     * cloud_out 裁剪后ROI船舶点云
     * timestamp 当前帧时间戳，单位s
     * 当前检测器状态
     */
    DetectorState processFrame(const pcl::PointCloud<PointT>::Ptr& cloud_in,
                              pcl::PointCloud<PointT>::Ptr& cloud_out,
                              double timestamp);

    // 获取是否船舶静止的布尔值（对外简易接口）
    bool isShipStatic() const;

    // 获取当前状态
    DetectorState getState() const;

    // 手动重置检测器（场景切换/目标丢失时调用）
    void reset();

private:
    Config cfg_;
    DetectorState state_;

    FrameMean prev_mean_;
    bool has_prev_frame_;
    int consecutive_good_cnt_;

    // 开始进入TRIGGING的时间戳
    double trigger_start_time_;
};

#endif
