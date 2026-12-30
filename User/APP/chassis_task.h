#ifndef __CHASSIS_TASK_H
#define __CHASSIS_TASK_H

#include "main.h"
#include "dm_drv.h"
#include "gimbal_task.h"

//静态参数，单位：m
#define VENUE_LENGTH
#define VENUE_WIDTH
#define WHEEL_RADIUS   0.05f
#define LENGTH1        1.8f   //由几何中心（起点）平移至货架
#define LENGTH2        2.8f	  //由货架平移至远端置物区
#define LENGTH3        0.3f   //由远端置物区平移至侧向置物区

#define WHEEL_L_S 0   //发送ID为0
#define WHEEL_L_F 2   //反馈ID为2
#define WHEEL_R_S 1
#define WHEEL_R_F 3

// 运动控制参数定义
//#define ACCEL_STEPS 100         // 加速段步数
//#define DECEL_STEPS 20         // 减速段步数
//#define CONST_STEPS 380         // 匀速段步数
//#define TOTAL_STEPS (ACCEL_STEPS + CONST_STEPS + DECEL_STEPS) // 总步数
#define MIN_SPEED 2.0f         // 最小速度(rad/s)
#define MAX_SPEED 15.0f         // 最大速度(rad/s)

typedef struct
{
  int accel_steps;
  int decel_steps;
  int const_steps;
  float max_speed;
  float min_speed;
} devide_t;

extern devide_t step_1;
extern devide_t step_2;
extern devide_t step_3;
extern devide_t step_4;

extern global_motor_t *chassis;

extern void Chassis_task(void);
extern void Chassis_init(void);

void controlled_move(float displacement,devide_t step_devide);

#endif



