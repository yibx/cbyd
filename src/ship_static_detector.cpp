#include "ship_static_detector.h"
#include <algorithm>

ShipStaticDetector::ShipStaticDetector(const Config& cfg)
    : cfg_(cfg),
      state_(STATE_IDLE),
      has_prev_frame_(false),
      consecutive_good_cnt_(0),
      trigger_start_time_(0.0)
{
}

ShipStaticDetector::DetectorState
ShipStaticDetector::processFrame(const pcl::PointCloud<PointT>::Ptr& cloud_in,
                                 pcl::PointCloud<PointT>::Ptr& cloud_out,
                                 double timestamp)
{
    cloud_out->clear();
    double sumX = 0.0, sumY = 0.0, sumZ = 0.0;
    int point_num = 0;

    // ROI区域筛选，沿用你的原始判断条件
    for (const auto& p : *cloud_in)
    {
        bool roiZ = (p.z > -0.4163) && (p.z < 1.0);
        double v1 = -0.634 * p.x + 0.773 * p.y;
        bool roi1 = (v1 > 1.08) && (v1 < 7.22);
        double v2 = 0.773 * p.x + 0.634 * p.y;
        bool roi2 = (v2 > 0.7) && (v2 < 3.7);

        if (roiZ && roi1 && roi2)
        {
            cloud_out->push_back(p);
            sumX += p.x;
            sumY += p.y;
            sumZ += p.z;
            point_num++;
        }
    }

    // 有效点不足，直接重置，回到IDLE
    if (point_num < cfg_.min_roi_point_num)
    {
        reset();
        state_ = STATE_IDLE;
        return state_;
    }

    FrameMean cur_mean;
    cur_mean.mx = sumX / point_num;
    cur_mean.my = sumY / point_num;
    cur_mean.mz = sumZ / point_num;

    // 没有上一帧，保存均值，IDLE
    if (!has_prev_frame_)
    {
        prev_mean_ = cur_mean;
        has_prev_frame_ = true;
        consecutive_good_cnt_ = 0;
        state_ = STATE_IDLE;
        return state_;
    }

    // 计算当前帧与上一帧均值差值
    double dx = fabs(cur_mean.mx - prev_mean_.mx);
    double dy = fabs(cur_mean.my - prev_mean_.my);
    double dz = fabs(cur_mean.mz - prev_mean_.mz);
    bool frame_ok = (dx < cfg_.pos_threshold_m) && (dy < cfg_.pos_threshold_m) && (dz < cfg_.pos_threshold_m);

    if (frame_ok)
    {
        consecutive_good_cnt_++;
    }
    else
    {
        // 任意一帧差值超限，计数清零，回到IDLE
        consecutive_good_cnt_ = 0;
        state_ = STATE_IDLE;
        prev_mean_ = cur_mean;
        return state_;
    }

    // 判断是否达到连续帧阈值
    if (consecutive_good_cnt_ >= cfg_.consecutive_frame_count)
    {
        if (state_ == STATE_IDLE)
        {
            // 刚满足连续帧条件，开启计时，进入防抖等待阶段
            trigger_start_time_ = timestamp;
            state_ = STATE_TRIGGING;
        }

        // 已经在等待防抖时间，判断时间是否达标
        if (state_ == STATE_TRIGGING)
        {
            double elapsed = timestamp - trigger_start_time_;
            if (elapsed >= cfg_.static_hold_sec)
            {
                state_ = STATE_STATIC;
            }
        }
        // state已经是STATIC，保持静止状态
    }
    else
    {
        // 连续帧条件还没满足，保持IDLE
        state_ = STATE_IDLE;
    }

    prev_mean_ = cur_mean;
    return state_;
}

bool ShipStaticDetector::isShipStatic() const
{
    return state_ == STATE_STATIC;
}

ShipStaticDetector::DetectorState ShipStaticDetector::getState() const
{
    return state_;
}

void ShipStaticDetector::reset()
{
    state_ = STATE_IDLE;
    has_prev_frame_ = false;
    consecutive_good_cnt_ = 0;
    trigger_start_time_ = 0.0;
}

