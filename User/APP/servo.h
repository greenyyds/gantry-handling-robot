#ifndef __SERVO_H
#define __SERVO_H

#include "chassis_task.h"
#include "gimbal_task.h"
#include "dm_drv.h"
#include "vision_usart.h"

void servo_catch();
void servo_release();
void servo_turn_xz();
void servo_turn_xy();

//定义舵机释放递增标志位
//volatile int release_index;

#endif