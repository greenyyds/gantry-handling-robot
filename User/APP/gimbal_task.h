#ifndef __GIMBAL_TASK_H
#define __GIMBAL_TASK_H

#include "main.h"
#include "dm_drv.h"
#include "pid.h"


#define AXIS_R_S 4
#define AXIS_X_S 5
#define AXIS_Y_S 6
#define AXIS_Z_S 7
#define AXIS_R_F 8
#define AXIS_X_F 9
#define AXIS_Y_F 10
#define AXIS_Z_F 11

//静态参数,单位：m(待调整)
#define X_RADIUS 0.017505
#define Y_RADIUS 0.014325
#define Z_RADIUS 0.035000
// R is a rotary axis commanded in the angle domain via needrad2true().
// It has no linear radius; do not call length2rad() for R.
#define R_ZERO_ANGLE 0.0f

extern float platform_abs_x[6];   //平台货箱绝对位置
extern float goal_abs_x[4];    //纸垛水平绝对位置
	
extern int platform_num[6];               //平台货箱对应编号
extern int goal_forward_num[4];            //前向纸垛对应编号
extern int goal_side_num[2];              //侧向纸垛对应编号
extern int goal_num[6];

typedef struct
{
  Gimbal_Motor_t gimbal_motor[4];
  Chassis_Motor_t chassis_motor[2];
	
} global_motor_t;


extern global_motor_t global_move;

void Gimbal_init(void);
void Gimbal_task(void);

#endif




