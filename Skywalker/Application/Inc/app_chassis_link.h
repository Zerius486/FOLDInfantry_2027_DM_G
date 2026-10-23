#ifndef APP_CHASSIS_LINK_H
#define APP_CHASSIS_LINK_H

#include <stdbool.h>
#include <stdint.h>

// 喵板 -> C 板底盘指令帧，定长 16 字节，与 C 板逐字节一致，字段顺序/字节序/帧头都不能改。
#pragma pack(push, 1)
typedef struct {
  uint8_t head[2];     // 帧头 'C','B'
  uint8_t seq;         // 帧序号，每发一帧 +1，溢出回绕
  uint8_t flags;       // bit0=使能；bit1=小陀螺；其余保留=0
  int16_t vx;          // 归一化 vx × 10000，∈[-10000,10000]
  int16_t vy;          // 归一化 vy × 10000
  int16_t wz;          // 归一化偏航角速度 × 10000（不含小陀螺偏置）
  int16_t reserved_0;  // 保留，必须 0
  int16_t reserved_1;  // 保留，必须 0
  uint16_t crc16;      // 对前 14 字节 GetCrc16，小端（低字节在前）
} ChassisCommandFrame;

// C 板 -> 喵板反馈帧，定长 20 字节（本侧只收，可选用于诊断）。
typedef struct {
  uint8_t head[2];        // 帧头 'C','F'
  uint8_t seq;
  uint8_t link_online;    // 1=C 板认为链路在线
  int16_t wheel_omega[4]; // 四轮转速 ×10000（rad/s）
  uint8_t temperature[4]; // 四轮温度（℃）
  uint8_t error_code;     // bit0=指令超时
  uint8_t reserved;
  uint16_t crc16;
} ChassisFeedbackFrame;
#pragma pack(pop)

// 帧长是协议的一部分，编译期卡死，防止以后改字段时悄悄变长。
_Static_assert(sizeof(ChassisCommandFrame) == 16,
               "ChassisCommandFrame must be 16 bytes");
_Static_assert(sizeof(ChassisFeedbackFrame) == 20,
               "ChassisFeedbackFrame must be 20 bytes");

enum { kChassisLinkScale = 10000 };

void ChassisLinkInit(void);
void ChassisLinkSendCommand(float vx, float vy, float wz, bool enable,
                            bool auto_spin);

#endif  // APP_CHASSIS_LINK_H
