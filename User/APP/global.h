#ifndef __GLOBAL_H
#define __GLOBAL_H

#include "chassis_task.h"
#include "gimbal_task.h"
#include "dm_drv.h"
#include "cmsis_os.h"
#include "arm_math.h"

/*底盘轮组控制*/
    //状态机定义
	typedef enum {
		STAGE_INIT,              // 初始化阶段
		STAGE_MOVE_TO_PICKUP,    // 移动至取货区阶段
		STAGE_WAIT_PICKUP,       // 拾取等待
		STAGE_RETURN_FIRST,      // 返回第一置物区阶段
		STAGE_WAIT_PLACE_FIRST,  // 新增放置等待
		STAGE_MOVE_SECOND,       // 返回第一置物区阶段
		STAGE_WAIT_PLACE_SECOND, // 新增二次放置等待
		STAGE_RETURN_HOME,       // 返回第一置物区阶段
		STAGE_COMPLETE           // 任务完成
	} MotionStage;

	// 时间冗余配置（单位：ms）
	#define PICKUP_DELAY       110000  // 拾取操作预留时间
	#define PLACE_FIRST_DELAY  113000  // 首次放置预留
	#define PLACE_SECOND_DELAY 35000  // 二次放置预留
    
	#define ERROR_TOLERANCE 5
	//全局控制结构体 
	typedef struct {
		volatile MotionStage currentStage;
		float targetPositions[4];
		int stageIndex;          // 状态标志位
		uint8_t motorReady;
		uint32_t waitStartTick;  // 等待开始时间戳
		uint8_t isWaiting;       // 等待状态标志
		
		float currentPosition;       // 当前累计位移 (m)
        float stageStartPosition;    // 阶段起始位移 (m)
        float stageTargetDisplacement; // 阶段目标位移 (m)
	} MotionController;

   
extern MotionController motctrl;
	
/*机构控制*/
	// 执行机构阶段定义
	typedef enum {
		ARM_STAGE_INIT,			    // 初始化阶段
		ARM_STAGE_PICKUP_FIRST,     //
		ARM_STAGE_GRAB_DOWN_FIRST,
		ARM_STAGE_PICKUP_SECOND,
		ARM_STAGE_GRAB_DOWN_SECOND,
		ARM_STAGE_PICKUP_THIRD,
		ARM_STAGE_GRAB_DOWN_THIRD,
		ARM_STAGE_PICKUP_FOURTH,
		ARM_STAGE_GRAB_DOWN_FOURTH,
		ARM_STAGE_PICKUP_FIFTH,
		ARM_STAGE_GRAB_DOWN_FIFTH,
		ARM_STAGE_PICKUP_SIXTH,
		ARM_STAGE_GRAB_DOWN_SIXTH,
		ARM_STAGE_WAITING_JUDGE_FIRST,
		ARM_STAGE_ARRIVE_FIRST,
		ARM_STAGE_SCANING_FIRST,
		ARM_STAGE_ACHIEVE_FIRST,
		ARM_STAGE_WAITING_JUDGE_SECOND,
		ARM_STAGE_ARRIVE_SECOND_L,
		ARM_STAGE_SCANING_ACHIEVE_SECOND_L,
		ARM_STAGE_ARRIVE_SECOND_R,
		ARM_STAGE_SCANING_ACHIEVE_SECOND_R,
		ARM_STAGE_FINAL_PLACE,
		ARM_STAGE_COMPLETE
	} ArmStage_t;
	
	// 时间延迟宏定义（单位：ms）
	#define GRAB_DOWN_DELAY         8000    // 下降抓取延迟
	#define LIFT_UP_DELAY           1500    // 提升货物延迟
	#define ROTATION_DELAY          1000    // 旋转到位延迟
	#define MOVE_TO_PLACE_DELAY     1000    // 移动到放置位置延迟
	#define PLACE_DOWN_DELAY        1000    // 下降放置延迟
	#define RETURN_HOME_DELAY       1000    // 返回安全位置延迟 
	
	#define ACHIEVE_DELAY           1000
	// 执行机构控制结构体
	typedef struct {
		ArmStage_t currentStage;
		uint8_t cargoIndex;
		uint8_t armReady;
		uint8_t isMoving;
		uint32_t waitStartTick;
		float pickupHeights[6];  // 六个货物的初始高度
		float placeHeight;       // 放置高度
	} ArmController;

#define ANGLE90_CW   PI/2     //顺时针90度位置
#define ANGLE90_AW	-PI/2     //逆时针90度位置
#define ANGLE180_CW  PI       //顺时针180度位置
#define ANGLE180_AW	-PI       //逆时针180度位置
#define ANGLE270_CW  PI*1.5   //顺时针270度位置
#define ANGLE270_AW	-PI*1.5   //逆时针270度位置
#define PLATFORM_LEFT_OFFSET  0.0f  // 左侧位置基准偏移
#define PLATFORM_RIGHT_OFFSET 0.0f  // 右侧位置基准偏移
#define GOAL_SPACING  0.46f	


	
extern ArmController armCtrl;	
	
int motor_speed_judge_pass(global_motor_t *gimbal);	
void motor_init(void);
void timvel_pass(global_motor_t *gimbal,int time);
	
#endif
