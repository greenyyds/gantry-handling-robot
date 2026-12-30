#include "global.h"
#include <math.h>

void motor_init(void)
	{
		Chassis_init();
		Gimbal_init();
	}
	
int motor_speed_judge_pass(global_motor_t *gimbal)
	{
		if
		(
		 fabsf(gimbal->gimbal_motor[0].para.vel) < 0.15f&&
		 fabsf(gimbal->gimbal_motor[1].para.vel) < 0.15f&&
         fabsf(gimbal->gimbal_motor[2].para.vel) < 0.15f&&
         fabsf(gimbal->gimbal_motor[3].para.vel) < 0.15f
		)
		return 0;
		else 
		return 1; 
	}
	
int x_speed_judge_pass(global_motor_t *gimbal)
	{
		if
		(
		 fabsf(gimbal->gimbal_motor[1].para.vel) < 0.15f
		)
		return 0;
		else 
		return 1; 
	}
	
int y_speed_judge_pass(global_motor_t *gimbal)
	{
		if
		(
         fabsf(gimbal->gimbal_motor[2].para.vel) < 0.15f
		)
		return 0;
		else 
		return 1; 
	}
	
int z_speed_judge_pass(global_motor_t *gimbal)
	{
		if
		(
         fabsf(gimbal->gimbal_motor[3].para.vel) < 0.15f
		)
		return 0;
		else 
		return 1; 
	}
	
int r_speed_judge_pass(global_motor_t *gimbal)
	{
		if
		(
		 fabsf(gimbal->gimbal_motor[0].para.vel) < 0.15f
		 
		)
		return 0;
		else 
		return 1; 
	}
	
void timvel_pass(global_motor_t *gimbal,int time)
    {
      osDelay(time);
      while(motor_speed_judge_pass(gimbal)){;}
    }
