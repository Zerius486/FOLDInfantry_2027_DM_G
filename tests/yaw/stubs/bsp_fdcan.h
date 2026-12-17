#ifndef TEST_BSP_FDCAN_H
#define TEST_BSP_FDCAN_H
#include "fdcan.h"
enum { kFdcanNbr = 3 };
typedef void (*FdcanRxCallback)(uint32_t, uint8_t *);
typedef struct {
  FDCAN_HandleTypeDef *hfdcan;
  struct { uint32_t DataLength; } rx_header;
  FdcanRxCallback callback;
} FdcanObject;
extern FdcanObject g_fdcan_object[kFdcanNbr];
void FdcanInit(FDCAN_HandleTypeDef *, FdcanRxCallback);
void FdcanTransmit(FDCAN_HandleTypeDef *, uint8_t *, uint32_t, uint32_t);
#endif
