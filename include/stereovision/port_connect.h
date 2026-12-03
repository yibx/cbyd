/**
 * @file    port_connect.h  (capture_box_demo 精简版)
 * @brief   线格式: pcie_image_data_t 头 + 原始 payload
 */

#ifndef PORT_CONNECT_H
#define PORT_CONNECT_H

#include <cstdint>

#pragma pack(push, 1)
typedef struct
{
    uint8_t  head;
    uint8_t  version;
    char     topic_name[128];
    uint8_t  crc8;
    uint64_t frame_seq;
    uint8_t  slot_state;
    uint8_t  resv[116];
} pcie_common_head_t;

typedef struct
{
    uint32_t frame_index;
    uint16_t width;
    uint16_t height;
    uint16_t data_type;
    float    frame_rate;
    float    exposure;
    float    again;
    float    dgain;
    float    temp;
    uint32_t img_size;
    uint64_t timestamp;
    uint32_t debug_info[256];
    uint16_t crc16;
} pcie_image_info_meta_t;

typedef struct
{
    pcie_common_head_t     common_head;
    pcie_image_info_meta_t image_info_meta;
    void                  *payload;  // 线格式中紧随结构体的原始数据
} pcie_image_data_t;

#pragma pack(pop)

// 命令协议宏 (与 ARM capture_box_project/src/inc/misc.h 同步)

// RELAY 命令
#define CMD_CAMERA_SETUP     "lvds_camera_setup"     // + " <ch> <filename>"
#define CMD_START_STREAMING  "lvds_pipeline_start"
#define CMD_RESTART          "lvds_system_restart"

// SRT 流控命令
#define SRT_CMD_STREAM_START "srt_stream_start"      // + " [limit]"
#define SRT_CMD_STREAM_STOP  "srt_stream_stop"
#define SRT_CMD_STREAM_STAT  "srt_stream_stat"
#define SRT_CMD_STREAM_FPS   "srt_stream_fps"        // + " <fps>"

#endif
