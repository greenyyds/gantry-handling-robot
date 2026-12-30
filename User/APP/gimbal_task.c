/**
  *********************************************************************
  * @file      Gimbal_task.c/h
  * @brief     该任务控制云台部分的电机，分别是一个DM4310和三个DM3519，这三个电机挂载在can1总线上
	*						DM4310发送id为4、接收id为8，
	*						DM3519发送id为5、接收id为9，
	*						DM3519发送id为6、接收id为10。
	*						DM3519发送id为7、接收id为11。
  * @note       
  * @history
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  *********************************************************************
  */
	
#include "gimbal_task.h"
#include "fdcan.h"
#include "cmsis_os.h"
#include "global.h"
#include "vision_usart.h"
#include "servo.h"
#include "bsp_PWM.h"

global_motor_t *gimbal = &global_move;

float platform_abs_x[6]={0.315f,0.107f,-0.115f,0.128f,-0.107f,-0.315f};   //平台货箱绝对位置(补偿后)
float goal_abs_x[4]={0.66f,0.23f,-0.23f,-0.66f};    //纸垛水平绝对位置
	
int platform_num[6]={6,4,2,1,5,3};               //平台货箱对应编号
int goal_forward_num[4]={6,2,4,0};            //前向纸垛对应编号
int goal_side_num[2]={0};              //侧向纸垛对应编号
int goal_num[6]={0};

// 执行机构全局控制初始化
	ArmController armCtrl = {
		.currentStage = ARM_STAGE_INIT,
		.cargoIndex = 0,
		.armReady = 0,
		.isMoving = 0,
		.placeHeight = 0.2f
	};

// 基于货物位置的执行坐标（示例值，需根据机械结构调整）
	const float cargoPositions[12][6] = {
		
		{0.049f,0.51f,0.255f},                           // 第一次落位{垂直高度(m), 水平位置(m), 轴向位置(m)}
		{0.130f,0.0f,0.316f,0.315f,ANGLE90_AW,0.15f},   // 第一次置物{垂直高度(m), 轴向位置(m), 垂直高度(m), 水平位置(m),旋转角度(rad),垂直高度(m)}
		{0.0f,0.0f,0.085f,0.255f},	                    // 第二次落位{水平位置(m), 旋转角度(rad),垂直高度(m),轴向位置(m)}
		{0.130f,0.0f,0.316f,0.107f,ANGLE90_AW,0.15f}, 	// 第二次置物{垂直高度(m), 轴向位置(m), 垂直高度(m),水平位置(m),旋转角度(rad),垂直高度(m)}
		{-0.51f,0.0f,0.085f,0.255f},                     // 第三次落位{水平位置(m), 旋转角度(rad),垂直高度(m),轴向位置(m)}
		{0.130f,0.0f,0.316f,-0.115f,ANGLE90_AW,0.15f},  // 第三次置物{垂直高度(m), 轴向位置(m), 垂直高度(m),水平位置(m),旋转角度(rad),垂直高度(m)}
		{-0.51f,0.38f,0.0f,0.255f},                      // 第四次落位{水平位置(m), 垂直高度(m),旋转角度(rad),轴向位置(m)}
		{0.456f,0.0f,-0.315f,ANGLE90_CW,0.145f},         // 第四次置物{垂直高度(m),轴向位置(m),水平位置(m),旋转角度(rad),垂直高度(m)}
		{0.0f,0.38f,0.0f,0.255f},                        // 第五次落位{水平位置(m),垂直高度(m),旋转角度(rad),轴向位置(m)}
	    {0.456f,0.0f,-0.107f,ANGLE90_CW,0.145f},         // 第五次置物{垂直高度(m), 轴向位置(m),水平位置(m),旋转角度(rad),垂直高度(m)}
		{0.51f,0.38f,0.0f,0.255f},                       // 第六次落位{水平位置(m),垂直高度(m),旋转角度(rad),轴向位置(m)}
		{0.456f,0.0f,0.128f,ANGLE90_CW,0.145f},          // 第六次置物{垂直高度(m), 轴向位置(m),水平位置(m),旋转角度(rad),垂直高度(m)}
		
	};	
    


	
void Gimbal_init(void)
{   
	
	gimbal_motor_init(&gimbal->gimbal_motor[0],AXIS_R_S,POS_MODE);//发送id为4
	gimbal_motor_init(&gimbal->gimbal_motor[1],AXIS_X_S,POS_MODE);//发送id为5
	gimbal_motor_init(&gimbal->gimbal_motor[2],AXIS_Y_S,POS_MODE);//发送id为6
	gimbal_motor_init(&gimbal->gimbal_motor[3],AXIS_Z_S,POS_MODE);//发送id为7
	

	for(int j=0;j<10;j++)
	{
	  enable_motor_mode(&hfdcan1,gimbal->gimbal_motor[0].para.id,gimbal->gimbal_motor[0].mode);
	  osDelay(1);
	}
	for(int j=0;j<10;j++)  
	{
	  enable_motor_mode(&hfdcan2,gimbal->gimbal_motor[1].para.id,gimbal->gimbal_motor[1].mode);
	  osDelay(1);   //因布线问题将横移轴控制电机置于can2总线
	}

	for(int j=0;j<10;j++)
	{
      enable_motor_mode(&hfdcan1,gimbal->gimbal_motor[2].para.id,gimbal->gimbal_motor[2].mode);
	  osDelay(1);
	}
	
	for(int j=0;j<10;j++)
	{
      enable_motor_mode(&hfdcan1,gimbal->gimbal_motor[3].para.id,gimbal->gimbal_motor[3].mode);
	  osDelay(1);
	}
	
}

void Gimbal_task(void) //注意补充舵机和视觉系统任务，时间条件可新增并修正为执行标志位转换条件
	                   //(例如舵机开合+适当延时) //可增加时间转速综合判断条件
{	
    //接收底盘状态标志位启动
    switch(armCtrl.currentStage)
    {
        case ARM_STAGE_INIT:
            if(motctrl.motorReady)
            {   
				save_motor_zero(&hfdcan1,AXIS_R_S,POS_MODE);
				digital_delay();
				save_motor_zero(&hfdcan2,AXIS_X_S,POS_MODE);
				digital_delay();
				save_motor_zero(&hfdcan1,AXIS_Z_S,POS_MODE);
				digital_delay();
				save_motor_zero(&hfdcan1,AXIS_Y_S,POS_MODE);
                armCtrl.currentStage = ARM_STAGE_PICKUP_FIRST;
            }
            break;

        case ARM_STAGE_PICKUP_FIRST:
            // 执行机构第一次落位
		    servo_open();
		    pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(cargoPositions[armCtrl.cargoIndex][0],Z_RADIUS),6);
		    osDelay(10);
		    pos_speed_ctrl(&hfdcan1,AXIS_Y_S,length2rad(cargoPositions[armCtrl.cargoIndex][2],Y_RADIUS),6);
            pos_speed_ctrl(&hfdcan2,AXIS_X_S,length2rad(cargoPositions[armCtrl.cargoIndex][1],X_RADIUS),8);
            digital_delay();
            armCtrl.currentStage = ARM_STAGE_GRAB_DOWN_FIRST;
            armCtrl.waitStartTick = HAL_GetTick();
            armCtrl.isMoving = 1;
            break;

        case ARM_STAGE_GRAB_DOWN_FIRST:
            if(armCtrl.isMoving && 
              (HAL_GetTick() - armCtrl.waitStartTick) >= 5200)
            {
			   armCtrl.cargoIndex++;
			   while(motor_speed_judge_pass(gimbal)){;}
			   osDelay(500);
			   servo_close();
			   osDelay(1000);
               // 第一次放置货物
			   pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(cargoPositions[armCtrl.cargoIndex][0],Z_RADIUS),7);
			   osDelay(1000);
//			   vision_handle();
			   for(int i=0;i<10;i++){pos_speed_ctrl(&hfdcan1,AXIS_Y_S,length2rad(cargoPositions[armCtrl.cargoIndex][1],Y_RADIUS),6);osDelay(10);}
			   osDelay(2500);
			   while(motor_speed_judge_pass(gimbal)){;}
			   pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(cargoPositions[armCtrl.cargoIndex][2],Z_RADIUS),7);
			   digital_delay();
			   pos_speed_ctrl(&hfdcan2,AXIS_X_S,length2rad(cargoPositions[armCtrl.cargoIndex][3],X_RADIUS),7);
			   osDelay(1500);
			   pos_speed_ctrl(&hfdcan1,AXIS_R_S,needrad2true(cargoPositions[armCtrl.cargoIndex][4]),6);
			   osDelay(2000);
			   while(motor_speed_judge_pass(gimbal)){;} 
			   pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(cargoPositions[armCtrl.cargoIndex][5],Z_RADIUS),7);
			   while(motor_speed_judge_pass(gimbal)){;}
               osDelay(1000);				   
			   servo_open();
			   //osDelay(500);
			   armCtrl.currentStage = ARM_STAGE_PICKUP_SECOND;
               armCtrl.waitStartTick = HAL_GetTick();
               armCtrl.isMoving = 1;
            }
            break;

        case ARM_STAGE_PICKUP_SECOND:
            if(armCtrl.isMoving && 
              (HAL_GetTick() - armCtrl.waitStartTick) >= 500)
            {
               armCtrl.cargoIndex++;
			   // 第二次落位
			   pos_speed_ctrl(&hfdcan2,AXIS_X_S,length2rad(cargoPositions[armCtrl.cargoIndex][0],X_RADIUS),7);
			   osDelay(2500);
			   pos_speed_ctrl(&hfdcan1,AXIS_R_S,needrad2true(cargoPositions[armCtrl.cargoIndex][1]),6);
			   osDelay(2500);
			   while(motor_speed_judge_pass(gimbal)){;}
			   pos_speed_ctrl(&hfdcan1,AXIS_Y_S,length2rad(cargoPositions[armCtrl.cargoIndex][3],Y_RADIUS),7);
			   osDelay(300);
               pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(cargoPositions[armCtrl.cargoIndex][2],Z_RADIUS),7);
               armCtrl.currentStage = ARM_STAGE_GRAB_DOWN_SECOND;
               armCtrl.waitStartTick = HAL_GetTick();
               armCtrl.isMoving = 1;
            }
            break;

        case ARM_STAGE_GRAB_DOWN_SECOND:
            if(armCtrl.isMoving && 
              (HAL_GetTick() - armCtrl.waitStartTick) >= 3500)
            {  
			   armCtrl.cargoIndex++;
			   while(motor_speed_judge_pass(gimbal)){;}
			   servo_close();
               // 第二次放置货物
			   osDelay(500);
			   pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(cargoPositions[armCtrl.cargoIndex][0],Z_RADIUS),7);
			   osDelay(500);
			   pos_speed_ctrl(&hfdcan1,AXIS_Y_S,length2rad(cargoPositions[armCtrl.cargoIndex][1],Y_RADIUS),6);
//			   vision_handle();
			   osDelay(2500);
			   while(motor_speed_judge_pass(gimbal)){;}
			   pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(cargoPositions[armCtrl.cargoIndex][2],Z_RADIUS),7);
			   digital_delay();
			   pos_speed_ctrl(&hfdcan2,AXIS_X_S,length2rad(cargoPositions[armCtrl.cargoIndex][3],X_RADIUS),7);
			   osDelay(1500);
			   pos_speed_ctrl(&hfdcan1,AXIS_R_S,needrad2true(cargoPositions[armCtrl.cargoIndex][4]),6);
			   osDelay(2000);
               while(motor_speed_judge_pass(gimbal)){;} 
			   pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(cargoPositions[armCtrl.cargoIndex][5],Z_RADIUS),7);
			   while(motor_speed_judge_pass(gimbal)){;}
			   osDelay(1000);				   
			   servo_open();
			   osDelay(500);
               armCtrl.currentStage = ARM_STAGE_PICKUP_THIRD;
               armCtrl.waitStartTick = HAL_GetTick();
               armCtrl.isMoving = 1;
            }
            break;

        case ARM_STAGE_PICKUP_THIRD:
            if(armCtrl.isMoving && 
              (HAL_GetTick() - armCtrl.waitStartTick) >= 500)
            {   
               armCtrl.cargoIndex++;
			   // 第三次落位
			   pos_speed_ctrl(&hfdcan2,AXIS_X_S,length2rad(cargoPositions[armCtrl.cargoIndex][0],X_RADIUS),7);
			   osDelay(2000);
			   pos_speed_ctrl(&hfdcan1,AXIS_R_S,needrad2true(cargoPositions[armCtrl.cargoIndex][1]),6);
			   osDelay(2400);
			   while(motor_speed_judge_pass(gimbal)){;}
               pos_speed_ctrl(&hfdcan1,AXIS_Y_S,length2rad(cargoPositions[armCtrl.cargoIndex][3],Y_RADIUS),6);
			   osDelay(300);
               pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(cargoPositions[armCtrl.cargoIndex][2],Z_RADIUS),7);
			  
               armCtrl.currentStage = ARM_STAGE_GRAB_DOWN_THIRD;
               armCtrl.waitStartTick = HAL_GetTick();
               armCtrl.isMoving = 1;
            }
            break;
        
		case ARM_STAGE_GRAB_DOWN_THIRD:
            if(armCtrl.isMoving && 
              (HAL_GetTick() - armCtrl.waitStartTick) >= 3500)
            {
			   armCtrl.cargoIndex++;
			   while(motor_speed_judge_pass(gimbal)){;}
			   servo_close();
               // 第三次放置货物
			   osDelay(500);
			   pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(cargoPositions[armCtrl.cargoIndex][0],Z_RADIUS),7);
			   osDelay(500);
			   pos_speed_ctrl(&hfdcan1,AXIS_Y_S,length2rad(cargoPositions[armCtrl.cargoIndex][1],Y_RADIUS),6);
//			   vision_handle();
			   osDelay(2500);
			   while(motor_speed_judge_pass(gimbal)){;}
			   pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(cargoPositions[armCtrl.cargoIndex][2],Z_RADIUS),7);
			   digital_delay();
			   pos_speed_ctrl(&hfdcan2,AXIS_X_S,length2rad(cargoPositions[armCtrl.cargoIndex][3],X_RADIUS),7);
			   osDelay(1700);
			   pos_speed_ctrl(&hfdcan1,AXIS_R_S,needrad2true(cargoPositions[armCtrl.cargoIndex][4]),6);
			   osDelay(2300);
               while(motor_speed_judge_pass(gimbal)){;} 
			   pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(cargoPositions[armCtrl.cargoIndex][5],Z_RADIUS),7);
			   osDelay(1300);				   
			   servo_open();
			   //osDelay(500);
			   armCtrl.currentStage = ARM_STAGE_PICKUP_FOURTH;
               armCtrl.waitStartTick = HAL_GetTick();
               armCtrl.isMoving = 1;
            }
            break;

        case ARM_STAGE_PICKUP_FOURTH:
            if(armCtrl.isMoving && 
              (HAL_GetTick() - armCtrl.waitStartTick) >= 500)
            {
               armCtrl.cargoIndex++;
			   // 第四次落位
               pos_speed_ctrl(&hfdcan2,AXIS_X_S,length2rad(cargoPositions[armCtrl.cargoIndex][0],X_RADIUS),7);
			   digital_delay();
			   pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(cargoPositions[armCtrl.cargoIndex][1],Z_RADIUS),7);
			   osDelay(2400);
			   pos_speed_ctrl(&hfdcan1,AXIS_R_S,needrad2true(cargoPositions[armCtrl.cargoIndex][2]),6);
			   while(motor_speed_judge_pass(gimbal)){;}
			   osDelay(1000);
               pos_speed_ctrl(&hfdcan1,AXIS_Y_S,length2rad(cargoPositions[armCtrl.cargoIndex][3],Y_RADIUS),6);
			   
               armCtrl.currentStage = ARM_STAGE_GRAB_DOWN_FOURTH;
               armCtrl.waitStartTick = HAL_GetTick();
               armCtrl.isMoving = 1;
            }
            break;

        case ARM_STAGE_GRAB_DOWN_FOURTH:
            if(armCtrl.isMoving && 
              (HAL_GetTick() - armCtrl.waitStartTick) >= 3500)
            {  
			   armCtrl.cargoIndex++;
			   while(motor_speed_judge_pass(gimbal)){;}
//			   vision_handle();
			   servo_close();
			   osDelay(500);
               // 第四次置物
               pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(cargoPositions[armCtrl.cargoIndex][0],Z_RADIUS),7);
			   osDelay(800);
		       pos_speed_ctrl(&hfdcan1,AXIS_Y_S,length2rad(cargoPositions[armCtrl.cargoIndex][1],Y_RADIUS),6);
			   osDelay(2500);
			   pos_speed_ctrl(&hfdcan2,AXIS_X_S,length2rad(cargoPositions[armCtrl.cargoIndex][2],X_RADIUS),7);   
			   osDelay(1800);
               pos_speed_ctrl(&hfdcan1,AXIS_R_S,needrad2true(cargoPositions[armCtrl.cargoIndex][3]),6);		   
			   osDelay(2000);
               while(motor_speed_judge_pass(gimbal)){;} 
			   pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(cargoPositions[armCtrl.cargoIndex][4],Z_RADIUS),7);
			   osDelay(1300);				   
			   servo_open();
			   //osDelay(500);
               armCtrl.currentStage = ARM_STAGE_PICKUP_FIFTH;
               armCtrl.waitStartTick = HAL_GetTick();
               armCtrl.isMoving = 1;
            }
            break;

        case ARM_STAGE_PICKUP_FIFTH:
            if(armCtrl.isMoving && 
              (HAL_GetTick() - armCtrl.waitStartTick) >= 500)
            {   
               armCtrl.cargoIndex++;
			   //第五次落位
			   pos_speed_ctrl(&hfdcan2,AXIS_X_S,length2rad(cargoPositions[armCtrl.cargoIndex][0],X_RADIUS),7);
			   osDelay(900);
		       pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(cargoPositions[armCtrl.cargoIndex][1],Z_RADIUS),7);
			   osDelay(2300);
			   pos_speed_ctrl(&hfdcan1,AXIS_R_S,needrad2true(cargoPositions[armCtrl.cargoIndex][2]),6);
			   osDelay(2400);
			   while(motor_speed_judge_pass(gimbal)){;}
			   pos_speed_ctrl(&hfdcan1,AXIS_Y_S,length2rad(cargoPositions[armCtrl.cargoIndex][3],Y_RADIUS),6);
               armCtrl.currentStage = ARM_STAGE_GRAB_DOWN_FIFTH;
               armCtrl.waitStartTick = HAL_GetTick();
               armCtrl.isMoving = 1;
            }
            break;
		
		case ARM_STAGE_GRAB_DOWN_FIFTH:
            if(armCtrl.isMoving && 
              (HAL_GetTick() - armCtrl.waitStartTick) >= 3500)
            {
			   armCtrl.cargoIndex++;
			   //第五次置物
			   while(motor_speed_judge_pass(gimbal)){;}
//			   vision_handle();
			   servo_close();
			   osDelay(500);
			   pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(cargoPositions[armCtrl.cargoIndex][0],Z_RADIUS),7);
			   osDelay(800);
		       pos_speed_ctrl(&hfdcan1,AXIS_Y_S,length2rad(cargoPositions[armCtrl.cargoIndex][1],Y_RADIUS),6);
			   osDelay(2500);
			   pos_speed_ctrl(&hfdcan2,AXIS_X_S,length2rad(cargoPositions[armCtrl.cargoIndex][2],X_RADIUS),7);   
			   osDelay(1800);
               pos_speed_ctrl(&hfdcan1,AXIS_R_S,needrad2true(cargoPositions[armCtrl.cargoIndex][3]),6);		   
			   osDelay(2000);
               while(motor_speed_judge_pass(gimbal)){;} 
			   pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(cargoPositions[armCtrl.cargoIndex][4],Z_RADIUS),7);
			   osDelay(1300);				   
			   servo_open();
			   //osDelay(500);
			   armCtrl.currentStage = ARM_STAGE_PICKUP_SIXTH;
               armCtrl.waitStartTick = HAL_GetTick();
               armCtrl.isMoving = 1;
            }
            break;

        case ARM_STAGE_PICKUP_SIXTH:
            if(armCtrl.isMoving && 
              (HAL_GetTick() - armCtrl.waitStartTick) >= 500)
            {
               armCtrl.cargoIndex++;
			   //第六次落位
			   pos_speed_ctrl(&hfdcan2,AXIS_X_S,length2rad(cargoPositions[armCtrl.cargoIndex][0],X_RADIUS),7);
			   osDelay(1000);
		       pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(cargoPositions[armCtrl.cargoIndex][1],Z_RADIUS),7);
			   osDelay(2500);
			   pos_speed_ctrl(&hfdcan1,AXIS_R_S,needrad2true(cargoPositions[armCtrl.cargoIndex][2]),6);
			   osDelay(2400);
			   while(motor_speed_judge_pass(gimbal)){;}
			   pos_speed_ctrl(&hfdcan1,AXIS_Y_S,length2rad(cargoPositions[armCtrl.cargoIndex][3],Y_RADIUS),6);
			   osDelay(300);
               armCtrl.currentStage = ARM_STAGE_GRAB_DOWN_SIXTH;
               armCtrl.waitStartTick = HAL_GetTick();
               armCtrl.isMoving = 1;
            }
            break;

        case ARM_STAGE_GRAB_DOWN_SIXTH:
            if(armCtrl.isMoving && 
              (HAL_GetTick() - armCtrl.waitStartTick) >= 3500)
            {  
			   armCtrl.cargoIndex++;
//			   vision_handle();
			   //第六次置物
			   while(motor_speed_judge_pass(gimbal)){;}
			   servo_close();
			   osDelay(500);
			   pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(cargoPositions[armCtrl.cargoIndex][0],Z_RADIUS),7);
			   osDelay(800);
		       for(int i=0;i<10;i++){pos_speed_ctrl(&hfdcan1,AXIS_Y_S,length2rad(cargoPositions[armCtrl.cargoIndex][1],Y_RADIUS),6);osDelay(10);}
			   osDelay(2500);
			   pos_speed_ctrl(&hfdcan2,AXIS_X_S,length2rad(cargoPositions[armCtrl.cargoIndex][2],X_RADIUS),7);   
			   osDelay(1800);
               pos_speed_ctrl(&hfdcan1,AXIS_R_S,needrad2true(cargoPositions[armCtrl.cargoIndex][3]),6);			   
			   osDelay(2000);
               while(motor_speed_judge_pass(gimbal)){;} 
			   pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(cargoPositions[armCtrl.cargoIndex][4],Z_RADIUS),7);
			   osDelay(1300);				   
			   servo_open();
			   osDelay(1500);
               armCtrl.currentStage = ARM_STAGE_ARRIVE_FIRST;
               armCtrl.waitStartTick = HAL_GetTick();
               armCtrl.isMoving = 1;
            }
            break;
			
////		case ARM_STAGE_WAITING_JUDGE_FIRST:
////			if(motctrl.currentStage == STAGE_RETURN_FIRST)
////			   armCtrl.currentStage = ARM_STAGE_ARRIVE_FIRST;
////			else break;
        
		case ARM_STAGE_ARRIVE_FIRST:
		    {
			   armCtrl.cargoIndex++;
			   
                //视觉扫描前第一次落位
			   pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(0.3f,Z_RADIUS),7);
			   digital_delay();
			   pos_speed_ctrl(&hfdcan2,AXIS_X_S,length2rad(0.62f,X_RADIUS),7);
			   osDelay(500);		   
//			   pos_speed_ctrl(&hfdcan1,AXIS_Y_S,length2rad(cargoPositions[armCtrl.cargoIndex][2],Y_RADIUS),6);
//			   digital_delay();
			   pos_speed_ctrl(&hfdcan1,AXIS_R_S,needrad2true(R_ZERO_ANGLE),6);
			   osDelay(2500);
			   
               armCtrl.currentStage = ARM_STAGE_SCANING_FIRST;
               armCtrl.waitStartTick = HAL_GetTick();
               armCtrl.isMoving = 1;
            }
            break;
		case ARM_STAGE_SCANING_FIRST:
			{  //对目标纸垛第一次扫描（正向）
			   //save_motor_zero(&hfdcan1,AXIS_R_S,POS_MODE);
			   for(int sca_cnt = 0;sca_cnt<4;sca_cnt++)
				{
				 while(motor_speed_judge_pass(gimbal)){;}
				 digital_delay();
//			     vision_handle();
				 osDelay(500);
				 pos_speed_ctrl(&hfdcan2,AXIS_X_S,length2rad(goal_abs_x[sca_cnt],X_RADIUS),8);
				 osDelay(3500);
				}
				while(motor_speed_judge_pass(gimbal)){;}
				for(int i=0;i<5;i++){pos_speed_ctrl(&hfdcan2,AXIS_X_S,length2rad(0,X_RADIUS),6);osDelay(5);}
				osDelay(2000);
			    for(int i=0;i<5;i++){pos_speed_ctrl(&hfdcan1,AXIS_R_S,needrad2true(ANGLE180_AW),5);osDelay(10);}
				osDelay(2500);
				while(motor_speed_judge_pass(gimbal)){;}
				osDelay(1500);
				armCtrl.currentStage = ARM_STAGE_ACHIEVE_FIRST;
				armCtrl.isMoving = 1;
			}
		break;
		
		
		case ARM_STAGE_ACHIEVE_FIRST:
		{   
			int   run_judge [4] = {1,1,1,1};//执行标志
		 	float pick_run_x[4] = {0};
			float down_run_x[4] = {0};
			float pick_run_r[4] = {0}; // 为4个货物分别存储旋转值
            float down_run_r[4] = {0};
			// 遍历平台货物位置
			for (int goal_f_idx = 0; goal_f_idx < 4; goal_f_idx++) 
			{
				float platform_x_offset;  // 平台位置对应的横移偏移
				// 跳过三角号位置
				if (goal_forward_num[goal_f_idx] == TRIANGLE_ID) {
					    run_judge[goal_f_idx] = 0;
						continue;
					}
				//int matched = 0;  // 添加匹配标志
				// 在目标区域中查找匹配项
				for (int plat_idx = 0; plat_idx < 6; plat_idx++) 
				{   
					
					uint8_t current_plat_num = platform_num[plat_idx];
					
					if ((goal_forward_num[goal_f_idx] == current_plat_num )&&(goal_forward_num[goal_f_idx]!= TRIANGLE_ID))
					{
					  // 根据平台位置确定基准偏移和旋转方向
						if (plat_idx < 3) {
						// 左侧三个位置：逆时针旋转
						platform_x_offset = PLATFORM_LEFT_OFFSET;
						pick_run_r[goal_f_idx] = needrad2true(ANGLE90_CW); // 独立存储
                        down_run_r[goal_f_idx] = 0;
						} else {
						// 右侧三个位置：顺时针旋转
						platform_x_offset = PLATFORM_RIGHT_OFFSET;
						pick_run_r[goal_f_idx] = needrad2true(ANGLE90_AW); // 独立存储
                        down_run_r[goal_f_idx] = 0;
							
					   }
						// 计算最终横移距离:目标绝对位置 + 旋转补偿
				        pick_run_x[goal_f_idx] = platform_abs_x[plat_idx]+platform_x_offset;
					    down_run_x[goal_f_idx] = goal_abs_x[goal_f_idx];
						  
						break; 
					}
				}
			}	
			     while(motor_speed_judge_pass(gimbal)){;}
				 osDelay(200);
				 save_motor_zero(&hfdcan1,AXIS_R_S,POS_MODE);
				 digital_delay();
			 for (int ach_cnt = 0; ach_cnt <4 ; ach_cnt ++)
			 {  
				if(run_judge[ach_cnt]==1)
				{
				 while (motor_speed_judge_pass(gimbal)){;}
				 for(int i=0;i<10;i++){pos_speed_ctrl(&hfdcan1,AXIS_Y_S,length2rad(0,Y_RADIUS),5);osDelay(10);}
				 osDelay(800);
				 pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(0.25f,Z_RADIUS),5);
				 digital_delay();
				 pos_speed_ctrl(&hfdcan2,AXIS_X_S,length2rad(pick_run_x[ach_cnt],X_RADIUS),6);
			     osDelay(4200);
			     for(int i=0;i<10;i++){pos_speed_ctrl(&hfdcan1,AXIS_R_S,pick_run_r[ach_cnt],5);osDelay(10);}
			     osDelay(2500);
			     while (motor_speed_judge_pass(gimbal)){;}
			     pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(0.150f,Z_RADIUS),5);
				 osDelay(2200);
				 servo_close();
				 osDelay(1500);
					   			 
				 while (motor_speed_judge_pass(gimbal)){;}
				 pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(0.425f,Z_RADIUS),5);
				 osDelay(1900);
				 pos_speed_ctrl(&hfdcan2,AXIS_X_S,length2rad(down_run_x[ach_cnt],X_RADIUS),6);
				 osDelay(300);
				 for(int i=0;i<10;i++){pos_speed_ctrl(&hfdcan1,AXIS_R_S,down_run_r[ach_cnt],5);osDelay(10);}
				 osDelay(5000);
				 while (motor_speed_judge_pass(gimbal)){;}
				 pos_speed_ctrl(&hfdcan1,AXIS_Y_S,length2rad(0.180f,Y_RADIUS),5);
				 osDelay(2300);
				 while (motor_speed_judge_pass(gimbal)){;}
			     pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(0.135f,Z_RADIUS),5);
				 osDelay(1800);
				 while (motor_speed_judge_pass(gimbal)){;}
				 servo_open();
				 osDelay(400);
			  }	 else continue;
			}
			 
			   osDelay(500);
		}	
		armCtrl.currentStage = ARM_STAGE_ARRIVE_SECOND_L;
	    break; 
	   
//	    case ARM_STAGE_WAITING_JUDGE_SECOND:
//			if(motctrl.currentStage == STAGE_MOVE_SECOND)
//			   armCtrl.currentStage = ARM_STAGE_ARRIVE_SECOND_L;
//			else break;
		case ARM_STAGE_ARRIVE_SECOND_L:
		{   
		   while (motor_speed_judge_pass(gimbal)){;}
			//视觉扫描前第二次落位(左侧)
		   pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(0.35f,Z_RADIUS),5);
		   osDelay(500);
		   pos_speed_ctrl(&hfdcan2,AXIS_X_S,length2rad(0,X_RADIUS),5);
		   osDelay(500);
		   for(int i = 0;i<10;i++){pos_speed_ctrl(&hfdcan1,AXIS_R_S,needrad2true(R_ZERO_ANGLE),5);osDelay(10);}
		   digital_delay();
		   pos_speed_ctrl(&hfdcan1,AXIS_Y_S,length2rad(0,Y_RADIUS),5);
		   while (motor_speed_judge_pass(gimbal)){;}
//		   vision_handle();
		   osDelay(7500);
		   
		   armCtrl.currentStage = ARM_STAGE_SCANING_ACHIEVE_SECOND_L;
		   armCtrl.waitStartTick = HAL_GetTick();
		   armCtrl.isMoving = 1;
		}
		break;
		
		case ARM_STAGE_SCANING_ACHIEVE_SECOND_L:
		{  int run_judge=1;
		int target_found = 0;
		   float pick_run_x = 0.0f;
		   float pick_run_r = 0.0f;
		   float down_run_r = 0.0f;
		   float side_run_x = 0;//注意设置值
			
		   if (goal_side_num[0] == TRIANGLE_ID) {
				run_judge = 0;
			}
		   for (int plat_idx = 0; plat_idx<6 ;plat_idx++)
			{   
				float platform_x_offset;
				// 根据平台位置确定基准偏移和旋转方向
					if (plat_idx < 3) {
					// 左侧三个位置：逆时针旋转
					platform_x_offset = PLATFORM_LEFT_OFFSET;
					pick_run_r = needrad2true(ANGLE90_CW); // 独立存储
                    down_run_r = needrad2true(ANGLE90_CW);
					} else  {
					// 右侧三个位置：顺时针旋转
					platform_x_offset = PLATFORM_RIGHT_OFFSET;
					pick_run_r = needrad2true(ANGLE90_AW); // 独立存储
                    down_run_r = needrad2true(ANGLE90_CW);
					}
				if ((platform_num[plat_idx] == goal_side_num[0])&&(goal_side_num[0]!= TRIANGLE_ID))
				{
					target_found = 1;
					pick_run_x = platform_abs_x[plat_idx]+platform_x_offset;
					side_run_x = 0.64f;
				}
			}
			if((run_judge == 1) && (target_found == 0))
			{
			    return;
			}
			if(run_judge == 1){
			while (motor_speed_judge_pass(gimbal)){;}

				 pos_speed_ctrl(&hfdcan1,AXIS_Y_S,length2rad(0,Y_RADIUS),5);
				 osDelay(800);
				 pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(0.25f,Z_RADIUS),5);
				 digital_delay();
				 pos_speed_ctrl(&hfdcan2,AXIS_X_S,length2rad(pick_run_x,X_RADIUS),6);
			     osDelay(4200);
			     for(int i=0;i<10;i++){pos_speed_ctrl(&hfdcan1,AXIS_R_S,pick_run_r,5);osDelay(10);}
			     osDelay(2500);
			     while (motor_speed_judge_pass(gimbal)){;}
			     pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(0.150f,Z_RADIUS),5);
				 osDelay(2200);
				 servo_close();
				 osDelay(1500);    
				
				 while (motor_speed_judge_pass(gimbal)){;}
				 pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(0.35f,Z_RADIUS),5);
				 osDelay(500);
				 pos_speed_ctrl(&hfdcan2,AXIS_X_S,length2rad(side_run_x,X_RADIUS),5);
				 osDelay(2000);
			     while (motor_speed_judge_pass(gimbal)){;}
				 digital_delay();
				 for(int i = 0;i<10;i++){pos_speed_ctrl(&hfdcan1,AXIS_R_S,down_run_r,5);osDelay(2);}
				 osDelay(2000);
//				 while (motor_speed_judge_pass(gimbal)){;}
//				 pos_speed_ctrl(&hfdcan1,AXIS_Y_S,length2rad(0,Y_RADIUS),5);
//				 osDelay(1500);
				 while (motor_speed_judge_pass(gimbal)){;}
			     pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(0.135f,Z_RADIUS),5);
				 osDelay(300);
				 servo_open();
				 osDelay(500);
		        }		 
			 armCtrl.currentStage = ARM_STAGE_ARRIVE_SECOND_R;
             armCtrl.waitStartTick = HAL_GetTick();
             armCtrl.isMoving = 1; 
		
	  }
	  break;
	  case ARM_STAGE_ARRIVE_SECOND_R:
		{   
		   while (motor_speed_judge_pass(gimbal)){;}
			//视觉扫描前第二次落位(右侧)
		   pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(0,Z_RADIUS),5);
		   digital_delay();
		   pos_speed_ctrl(&hfdcan2,AXIS_X_S,length2rad(0,X_RADIUS),5);
		   digital_delay();
		   pos_speed_ctrl(&hfdcan1,AXIS_R_S,needrad2true(R_ZERO_ANGLE),5);
		   digital_delay();
		   pos_speed_ctrl(&hfdcan1,AXIS_Y_S,length2rad(0,Y_RADIUS),5);
		   while (motor_speed_judge_pass(gimbal)){;}
//		   vision_handle();
		   osDelay(500);
		   
		   armCtrl.currentStage = ARM_STAGE_SCANING_ACHIEVE_SECOND_R;
		   armCtrl.waitStartTick = HAL_GetTick();
		   armCtrl.isMoving = 1;
		}
      break;
	  
      case ARM_STAGE_SCANING_ACHIEVE_SECOND_R:	
	  {  
		 int run_judge=1;
		 int target_found = 0;
		 float pick_run_x = 0.0f;
		 float pick_run_r = 0.0f;
		 float down_run_r = 0.0f;
		 float side_run_x = 0;//注意设置值
			
		   if (goal_side_num[1] == TRIANGLE_ID) {
				run_judge = 0;
			}
		   for (int plat_idx = 0; plat_idx<6 ;plat_idx++)
			{   
				float platform_x_offset;
				// 根据平台位置确定基准偏移和旋转方向
					if (plat_idx < 3) {
					// 左侧三个位置：逆时针旋转
					platform_x_offset = PLATFORM_LEFT_OFFSET;
					pick_run_r = needrad2true(ANGLE90_AW); // 独立存储
                    down_run_r = needrad2true(ANGLE90_AW);
					} else  {
					// 右侧三个位置：顺时针旋转
					platform_x_offset = PLATFORM_RIGHT_OFFSET;
					pick_run_r = needrad2true(ANGLE90_CW); // 独立存储
                    down_run_r = needrad2true(ANGLE90_AW);
					}
				if ((platform_num[plat_idx] == goal_side_num[1])&&(goal_side_num[1]!= TRIANGLE_ID))
				{
					target_found = 1;
					pick_run_x = platform_abs_x[plat_idx]+platform_x_offset;
					side_run_x = -0.64f;
				}
			}
			if((run_judge == 1) && (target_found == 0))
			{
			    return;
			}
			if(run_judge == 1){
			while (motor_speed_judge_pass(gimbal)){;}
				 pos_speed_ctrl(&hfdcan1,AXIS_Y_S,length2rad(0,Y_RADIUS),5);
				 osDelay(800);
				 pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(0.25f,Z_RADIUS),5);
				 digital_delay();
				 pos_speed_ctrl(&hfdcan2,AXIS_X_S,length2rad(pick_run_x,X_RADIUS),6);
			     osDelay(4200);
			     for(int i=0;i<10;i++){pos_speed_ctrl(&hfdcan1,AXIS_R_S,pick_run_r,5);osDelay(10);}
			     osDelay(2500);
			     while (motor_speed_judge_pass(gimbal)){;}
			     pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(0.150f,Z_RADIUS),5);
				 osDelay(2200);
				 servo_close();
				 osDelay(1500); 
					    
				 while (motor_speed_judge_pass(gimbal)){;}
				 pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(0.35f,Z_RADIUS),5);
				 osDelay(500);
				 pos_speed_ctrl(&hfdcan2,AXIS_X_S,length2rad(side_run_x,X_RADIUS),5);
				 osDelay(2000);
			     while (motor_speed_judge_pass(gimbal)){;}
				 digital_delay();
				 pos_speed_ctrl(&hfdcan1,AXIS_R_S,down_run_r,5);
				 osDelay(2000);
//				 while (motor_speed_judge_pass(gimbal)){;}
//				 pos_speed_ctrl(&hfdcan1,AXIS_Y_S,length2rad(0,Y_RADIUS),5);
//				 osDelay(1500);
				 while (motor_speed_judge_pass(gimbal)){;}
			     pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(0.135f,Z_RADIUS),5);
				 osDelay(300);
				 servo_open();
				 osDelay(500);
				}	 
			 armCtrl.currentStage = ARM_STAGE_FINAL_PLACE;
             armCtrl.waitStartTick = HAL_GetTick();
             armCtrl.isMoving = 1; 
		
		}
	  break;
	  case ARM_STAGE_FINAL_PLACE:
	  { 
		int   sum_num = 21;
		int   target_found = 0;
		float pick_run_x = 0.0f;
		float pick_run_r = 0.0f;
		float down_run_r = 0.0f;
		float side_run_x = 0.0f;
		for(int plat_idx= 1;plat_idx<=6;plat_idx++)
		  {
		    for(int goal_idx= 0;goal_idx<6;goal_idx++)
			  {
			    if(goal_num[goal_idx]==plat_idx)
				sum_num -= goal_num[goal_idx];
				break;
			  }
		  }
		 
		for(int plat_idx= 0;plat_idx < 6;plat_idx++)
		  {
			 
			// 根据平台位置确定基准偏移和旋转方向
			if (plat_idx < 3) {
			// 左侧三个位置：逆时针旋转
			pick_run_r = needrad2true(ANGLE90_AW); // 独立存储
			down_run_r = needrad2true(ANGLE90_AW);
			} else {
			// 右侧三个位置：顺时针旋转
			pick_run_r = needrad2true(ANGLE90_CW); // 独立存储
			down_run_r = needrad2true(ANGLE90_AW);
			}
			
			if(platform_num[plat_idx] == sum_num)
			{
			 target_found = 1;
			 pick_run_x = platform_abs_x[plat_idx];
			 side_run_x = -0.64f;
			}
		  }
		 
         if(target_found == 0)
         {
             /* Missing/invalid target data: hold without commanding the axes. */
             return;
         }
         while (motor_speed_judge_pass(gimbal)){;}
		 pos_speed_ctrl(&hfdcan1,AXIS_Y_S,length2rad(0,Y_RADIUS),5);
		 osDelay(800);
		 pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(0.25f,Z_RADIUS),5);
		 digital_delay();
		 pos_speed_ctrl(&hfdcan2,AXIS_X_S,length2rad(pick_run_x,X_RADIUS),6);
		 osDelay(4200);
		 for(int i=0;i<10;i++){pos_speed_ctrl(&hfdcan1,AXIS_R_S,pick_run_r,5);osDelay(10);}
		 osDelay(2500);
		 while (motor_speed_judge_pass(gimbal)){;}
		 pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(0.150f,Z_RADIUS),5);
		 osDelay(2200);
		 servo_close();
		 osDelay(1500); 
				
		 while (motor_speed_judge_pass(gimbal)){;}
		 pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(0.35f,Z_RADIUS),5);
		 osDelay(500);
		 pos_speed_ctrl(&hfdcan2,AXIS_X_S,length2rad(side_run_x,X_RADIUS),5);
		 osDelay(2000);
		 while (motor_speed_judge_pass(gimbal)){;}
		 digital_delay();
		 for(int i=0;i<10;i++){pos_speed_ctrl(&hfdcan1,AXIS_R_S,down_run_r,5);osDelay(1);}
		 osDelay(2000);
//				 while (motor_speed_judge_pass(gimbal)){;}
//				 pos_speed_ctrl(&hfdcan1,AXIS_Y_S,length2rad(0,Y_RADIUS),5);
//				 osDelay(1500);
		 while (motor_speed_judge_pass(gimbal)){;}
		 pos_speed_ctrl(&hfdcan1,AXIS_Z_S,length2rad(0.135f,Z_RADIUS),5);
		 osDelay(300);
		 servo_open();
		 osDelay(500);
			
       armCtrl.currentStage = ARM_STAGE_COMPLETE;			 
		 
	  }
      break;
	  
      case ARM_STAGE_COMPLETE:
           return;  // 所有货物处理完成，停止
            
      default:
            break; 
    }
}






