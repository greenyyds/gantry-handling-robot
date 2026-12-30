/**
  *********************************************************************
  * @file      chassis_task.c/h
  * @brief     该任务控制底盘轮组的电机，分别是两个DM3519，这两个电机挂载在can2总线上
	*						 DM3519发送id为0、接收id为2，
	*						 DM3519发送id为1、接收id为3，
  * @note       
  * @history
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  *********************************************************************
  */
	
#include "chassis_task.h"
#include "fdcan.h"
#include "cmsis_os.h"
#include "pid.h"
#include "global.h"
#include "arm_math.h"
#include <math.h>


//全局控制初始化
	MotionController motctrl = {
		.currentStage = STAGE_INIT,
		.targetPositions = {-1.85f, 2.81f, -2.6f, -0.00f},
		.stageIndex = 0,
		.motorReady = 0,
		.isWaiting = 0
	};

//斜坡规划时序协同关键参数	
devide_t step_1={
     .accel_steps =1350,
     .decel_steps =20,
     .const_steps =1000,
	 .max_speed = 30.0f,
	 .min_speed = 8.0f,
};

devide_t step_2={
     .accel_steps =240,
     .decel_steps =35,
     .const_steps =225,
	 .max_speed = 11.0f,
	 .min_speed = 2.0f,
};

devide_t step_3={
     .accel_steps =30,
     .decel_steps =0,
     .const_steps =10,
	 .max_speed = 1.0f,
	 .min_speed = 0.5f,
};

devide_t step_4={
     .accel_steps =100,
     .decel_steps =20,
     .const_steps =380,
	 .max_speed = 15.0f,
	 .min_speed = 2.0f,
};

global_motor_t *chassis = &global_move;

void Chassis_init(void)
{	
	chassis_motor_init(&chassis->chassis_motor[0],WHEEL_L_S,POS_MODE);//发送id为0
	chassis_motor_init(&chassis->chassis_motor[1],WHEEL_R_S,POS_MODE);//发送id为1
	

	for(int j=0;j<10;j++)
	{
	  enable_motor_mode(&hfdcan2,chassis->chassis_motor[0].para.id,chassis->chassis_motor[0].mode);
	  osDelay(1);
	}
	for(int j=0;j<10;j++)
	{
	  enable_motor_mode(&hfdcan2,chassis->chassis_motor[1].para.id,chassis->chassis_motor[1].mode);
	  osDelay(1);
	}
	
}

void Chassis_task(void)
{	
	
    static float currentPosition = 0.0;
    motctrl.motorReady = 1;
	
    switch(motctrl.currentStage) {
        case STAGE_INIT:
            if(motctrl.motorReady) {
               motctrl.currentStage = STAGE_MOVE_TO_PICKUP;
			   save_motor_zero(&hfdcan2,chassis->chassis_motor[0].para.id,POS_MODE);
//			   //digital_delay();
			   save_motor_zero(&hfdcan2,chassis->chassis_motor[1].para.id,POS_MODE);
               
            }
            break;
            
        case STAGE_MOVE_TO_PICKUP:
			
  
//		    controlled_move(motctrl.targetPositions[motctrl.stageIndex],step_1);
		    pos_speed_ctrl(&hfdcan2, WHEEL_R_S, -length2rad(motctrl.targetPositions[motctrl.stageIndex],WHEEL_RADIUS), -6.5);
		    pos_speed_ctrl(&hfdcan2, WHEEL_L_S, length2rad(motctrl.targetPositions[motctrl.stageIndex],WHEEL_RADIUS), 6.5);
            
            currentPosition += motctrl.targetPositions[motctrl.stageIndex];
            motctrl.currentStage = STAGE_WAIT_PICKUP; // 进入等待阶段
            motctrl.waitStartTick = HAL_GetTick(); // 记录等待起始时间
            motctrl.isWaiting = 1;
                
            break;
            
        case STAGE_WAIT_PICKUP:
            if(motctrl.isWaiting && 
              (HAL_GetTick() - motctrl.waitStartTick) >= PICKUP_DELAY&&
			   fabsf(chassis->chassis_motor[0].para.vel) < 0.15f&&
			   fabsf(chassis->chassis_motor[1].para.vel) < 0.15f) 
			{
                motctrl.stageIndex++;
                motctrl.currentStage = STAGE_RETURN_FIRST;
				save_motor_zero(&hfdcan2,chassis->chassis_motor[0].para.id,POS_MODE);
				save_motor_zero(&hfdcan2,chassis->chassis_motor[1].para.id,POS_MODE);
                motctrl.isWaiting = 0;
               
            }
            break;
            
        case STAGE_RETURN_FIRST:
            //controlled_move(motctrl.targetPositions[motctrl.stageIndex],step_2);
		    pos_speed_ctrl(&hfdcan2, WHEEL_L_S, length2rad(motctrl.targetPositions[motctrl.stageIndex],WHEEL_RADIUS), 8.5);
            pos_speed_ctrl(&hfdcan2, WHEEL_R_S, -length2rad(motctrl.targetPositions[motctrl.stageIndex],WHEEL_RADIUS), -8.5);
			currentPosition += motctrl.targetPositions[motctrl.stageIndex];
			motctrl.currentStage = STAGE_WAIT_PLACE_FIRST;
			motctrl.waitStartTick = HAL_GetTick();
			motctrl.isWaiting = 1;
               
            break;
            
        case STAGE_WAIT_PLACE_FIRST:
            if(motctrl.isWaiting && 
              (HAL_GetTick() - motctrl.waitStartTick) >= PLACE_FIRST_DELAY&&
			   fabsf(chassis->chassis_motor[0].para.vel) < 0.15f&&
			   fabsf(chassis->chassis_motor[1].para.vel) < 0.15f) 
			{
                motctrl.stageIndex++;
                motctrl.currentStage = STAGE_MOVE_SECOND;
				save_motor_zero(&hfdcan2,chassis->chassis_motor[0].para.id,POS_MODE);
				save_motor_zero(&hfdcan2,chassis->chassis_motor[1].para.id,POS_MODE);
                motctrl.isWaiting = 0;
                
            }
            break;
            
        case STAGE_MOVE_SECOND:
            //controlled_move(motctrl.targetPositions[motctrl.stageIndex],step_3);
		    pos_speed_ctrl(&hfdcan2, WHEEL_L_S, length2rad(motctrl.targetPositions[motctrl.stageIndex],WHEEL_RADIUS), 6.5);
		    osDelay(1);
            pos_speed_ctrl(&hfdcan2, WHEEL_R_S, -length2rad(motctrl.targetPositions[motctrl.stageIndex],WHEEL_RADIUS), -6.5);
			currentPosition += motctrl.targetPositions[motctrl.stageIndex];
		    motctrl.currentStage = STAGE_WAIT_PLACE_SECOND;
			motctrl.waitStartTick = HAL_GetTick();
		    motctrl.isWaiting = 1;
		    
		    break;
		
		case STAGE_WAIT_PLACE_SECOND:
			if(motctrl.isWaiting && 
              (HAL_GetTick() - motctrl.waitStartTick) >= PLACE_SECOND_DELAY&&
			   fabsf(chassis->chassis_motor[0].para.vel) < 0.15f&&
			   fabsf(chassis->chassis_motor[1].para.vel) < 0.15f) 
			{
                motctrl.stageIndex++;
                motctrl.currentStage = STAGE_RETURN_HOME;
				save_motor_zero(&hfdcan2,chassis->chassis_motor[0].para.id,POS_MODE);
				save_motor_zero(&hfdcan2,chassis->chassis_motor[1].para.id,POS_MODE);
                motctrl.isWaiting = 0;
                
            }
            break;
			
		case STAGE_RETURN_HOME:
		    //controlled_move(motctrl.targetPositions[motctrl.stageIndex],step_4);
		    pos_speed_ctrl(&hfdcan2, WHEEL_L_S, length2rad(motctrl.targetPositions[motctrl.stageIndex],WHEEL_RADIUS), 7.5);
		    osDelay(1);
            pos_speed_ctrl(&hfdcan2, WHEEL_R_S, -length2rad(motctrl.targetPositions[motctrl.stageIndex],WHEEL_RADIUS), -7.5);
			currentPosition += motctrl.targetPositions[motctrl.stageIndex];
		    motctrl.currentStage = STAGE_COMPLETE;
			motctrl.waitStartTick = HAL_GetTick();
		    motctrl.isWaiting = 1;
		    
		    break;
		case STAGE_COMPLETE:
			
		    return;
		
        default:
            break;
    }
}


// 运动控制斜坡规划函数
void controlled_move(float displacement,devide_t step_devide) {
    // 计算左右轮位移和方向
    float rad_displacement = length2rad(fabs(displacement), WHEEL_RADIUS);
    float direction = (displacement > 0) ? 1.0f : -1.0f;
    int total_steps = step_devide.accel_steps+step_devide.decel_steps+step_devide.const_steps;
    for (int step = 0; step < total_steps; step++) {
        // 计算当前速度 (梯形速度曲线)
        float current_speed;
        if (step < step_devide.accel_steps) {
            // 加速段：线性加速
            current_speed = MIN_SPEED + (MAX_SPEED - MIN_SPEED) * 
                         (float)step / (step_devide.accel_steps - 1);
        } 
        else if (step < step_devide.accel_steps + step_devide.const_steps) {
            // 匀速段
            current_speed = MAX_SPEED;
        } 
        else {
            // 减速段：线性减速
            int decel_step = step - (step_devide.accel_steps + step_devide.const_steps);
            current_speed = MAX_SPEED - (MAX_SPEED - MIN_SPEED) * 
                         (float)decel_step / (step_devide.decel_steps - 1);
        }
        
        // 计算当前位置 (等距分段)
        float progress = (float)step / (total_steps - 1);
        float current_pos = rad_displacement * progress * direction;
        
        // 发送控制指令 (右轮反向)
        pos_speed_ctrl_chassis(&hfdcan2, WHEEL_L_S, current_pos, current_speed);
        pos_speed_ctrl_chassis(&hfdcan2, WHEEL_R_S, -current_pos, -current_speed);
        
        // 精确延时
        osDelay(1);
    }
   
}



