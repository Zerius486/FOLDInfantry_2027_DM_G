#include "app_chassis_link.h"

#include <string.h>

#include "alg_crc.h"
#include "bsp_uart.h"
#include "usart.h"  // 提供 huart7 的 extern 声明

enum {
  kCommandHead0 = 'C',
  kCommandHead1 = 'B',
  kFlagEnable = 0x01U,
  kFlagAutoSpin = 0x02U,
};

static uint8_t g_chassis_link_seq;
static volatile bool g_chassis_link_initialized;

// UART7 接收回调（中断上下文）。底盘纯发送场景可留空；若要做链路诊断，
// 在此按 'C','F' 帧头 + CheckCrc16 解析 ChassisFeedbackFrame 即可，不要做阻塞调用。
static void ChassisLinkRxCallback(uint8_t *rx_buffer, uint16_t rx_length) {
  (void)rx_buffer;
  (void)rx_length;
}

// UART7：TX = PE8，RX = PE7（手册第 8 页 3-pin 串口表 + 管脚配置图，纯 TTL）。
void ChassisLinkInit(void) {
  if (g_chassis_link_initialized) {
    return;
  }
  g_chassis_link_initialized = true;
  UartInit(&huart7, ChassisLinkRxCallback);
}

void ChassisLinkSendCommand(float vx, float vy, float wz, bool enable,
                            bool auto_spin) {
  ChassisCommandFrame frame;
  memset(&frame, 0, sizeof(frame));
  frame.head[0] = kCommandHead0;
  frame.head[1] = kCommandHead1;
  frame.seq = g_chassis_link_seq++;
  frame.flags = 0U;
  if (enable) {
    frame.flags |= kFlagEnable;
  }
  if (auto_spin) {
    frame.flags |= kFlagAutoSpin;
  }

  float cvx = vx < -1.0f ? -1.0f : (vx > 1.0f ? 1.0f : vx);
  float cvy = vy < -1.0f ? -1.0f : (vy > 1.0f ? 1.0f : vy);
  float cwz = wz < -1.0f ? -1.0f : (wz > 1.0f ? 1.0f : wz);
  frame.vx = (int16_t)(cvx * (float)kChassisLinkScale);
  frame.vy = (int16_t)(cvy * (float)kChassisLinkScale);
  frame.wz = (int16_t)(cwz * (float)kChassisLinkScale);

  frame.crc16 = GetCrc16((uint8_t *)&frame,
                         (uint16_t)(sizeof(frame) - sizeof(uint16_t)));
  UartTransmit(&huart7, (uint8_t *)&frame, (uint16_t)sizeof(frame));
}
