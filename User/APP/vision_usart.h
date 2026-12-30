#ifndef __VISION_USART_H
#define __VISION_USART_H

#include "stm32h7xx_hal.h"
#include "global.h"

/*
向外部传递的有用的为
goal_forward_num[goal_forward_numCOUNT]//底拍的纸垛应放的箱子的索引按扫描顺序存入的数组
goal_side_num[goal_side_numCOUNT]//前排的纸垛应放的箱子的索引按扫描顺序存入的数组
ext_placementStrategy;  // 放置策略标志，判断未匹配的箱子放置在倒数第一个还是倒数第二个箱子
ext_unassignedBoxIndex; // 未分配箱子的索引
*/

#define BOX_CNT 6    // 箱子/纸垛总数
#define FRAME_LENGTH 4 // 帧格式: [0xAA] +[第几个发送的数字]+[数据] + [0xBB],第一位0/1，具体的数字
#define TRIANGLE_ID  0
/*0 3 1 5 2 4//对应的位置（先识别完再放）
2 3 4 5 6 1
0 2 5 3 1 4
0 2 5 3 1
0 3 */
#define is_debug ture
#define FRAME_HEADER 0xAA     // 帧头
#define FRAME_TERMINATOR 0xBB // 帧尾
#define INVALID_BOX_VALUE 10  // 无效箱子标记值
#define goal_forward_numCOUNT 4    // 底排的箱子总数
#define goal_side_numCOUNT 2     // 前排箱子的总数
#define CMD_ACK 0x02          // ACK命令
#define sign_strat 0X01    //开启通讯的标志
#define CMD_NACK 0x03         // NACK命令
#define TIMEOUT_MS 200        // 超时时间200ms


/* 初始化数组 */
void InitArrays(void);
void StartUartTransmit(void);
void StartUartReceive(void);
void vision_usart_Init(void);
void StopUart_TR(void);
int ParseData(uint8_t rawData);
int IsBoxData(uint8_t data);
int IsPileData(uint8_t data);
int CountOnes(uint8_t byte);
int CheckParity(void);
int Frame_Validation(void);
void Send_Response(uint8_t seq, uint8_t cmd_type);
//void Process_Valid_Data();
void Timeout_handle(void);
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size);
void vision_handle(void);


	
#endif /* __VISION_USART_H */
