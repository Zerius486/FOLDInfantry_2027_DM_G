#ifndef TEST_FDCAN_H
#define TEST_FDCAN_H
#include <stdint.h>
typedef struct { unsigned index; } FDCAN_HandleTypeDef;
extern FDCAN_HandleTypeDef hfdcan1, hfdcan2, hfdcan3;
#define FDCAN_DLC_BYTES_8 8U
#endif
