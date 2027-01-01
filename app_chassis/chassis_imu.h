#ifndef CHASSIS_IMU_H
#define CHASSIS_IMU_H

#include "lib_imu_eskf.h"

int8_t ChassisImuInit(void);
/* 返回本车 IMU 的最新姿态，下一拍更新时覆盖。 */
const LibImuEskfData_s *ChassisImuUpdate(void);
uint8_t ChassisImuOnline(void);

#endif
