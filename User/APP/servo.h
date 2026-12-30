#ifndef __SERVO_H
#define __SERVO_H

#include "chassis_task.h"
#include "gimbal_task.h"
#include "dm_drv.h"
#include "vision_usart.h"

void servo_catch(void);
void servo_release(void);
void servo_turn_xz(void);
void servo_turn_xy(void);

//定义舵机释放递增标志位
//volatile int release_index;

#endif
