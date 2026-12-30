#include "vision_usart.h"
#include "stm32h7xx_hal.h"
#include"system_stm32h7xx.h"
#include "usart.h"
#include <string.h>
#include "stm32h7xx_it.h"
#include <tim.h>
#include"FreeRTOSConfig.h"
#include"cmsis_os.h"
/*	
向外部传递的有用的为
goal_forward_num[goal_forward_numCOUNT]//底拍的纸垛应放的箱子的索引按扫描顺序存入的数组
goal_side_num[goal_side_numCOUNT]//前排的纸垛应放的箱子的索引按扫描顺序存入的数组
ext_placementStrategy;  // 放置策略标志，判断未匹配的箱子放置在倒数第一个还是倒数第二个箱子
ext_unassignedBoxIndex; // 未分配箱子的索引
*/

#define BOX_COUNT 6    // 箱子/纸垛总数
#define FRAME_LENGTH 4 // 帧格式: [0xAA] +[第几个发送的数字]+[数据] + [0xBB],第一位0/1，具体的数字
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



extern DMA_HandleTypeDef hdma_usart10_rx; // 串口10
extern DMA_HandleTypeDef hdma_usart10_tx;







uint8_t recall_servo[4]={0,0,0,0};
uint8_t debug[4]={0,0,0,0};
uint8_t start_test[] = {FRAME_HEADER, 1,sign_strat, FRAME_TERMINATOR};
uint8_t start_data[] = {FRAME_HEADER, 1, FRAME_TERMINATOR};
uint8_t g_uartReceiveBuf[FRAME_LENGTH]; // 串口接收缓冲区
uint8_t Start_communication_ry[FRAME_LENGTH];
int g_boxReceiveIndex = 0;              // 当前接收的箱子数据索引
int g_unmatchedBoxIndex = -1;           // 未匹配箱子的索引,初始化为-1
int ext_matchedBoxIndex[BOX_COUNT] = {-1, -1, -1, -1, -1, -1}; // 当前匹配的箱子索引
int g_pileReceiveCount = 0;             // 已接收纸垛计数
int sign_time=0;													//是否调用超时处理函数的标志位
int sign_time_start=0;
int sign_transmit;											//标志是否接收到正确的开始回复
int data_order_number = 1;
int sign_servo=0;
int ext_unassignedBoxIndex;                            // 未分配箱子的索引
int ext_placementStrategy;                             // 放置策略标志,判断未匹配的箱子放置在倒数第一个还是倒数第二个箱子
int test_num;
uint8_t parsedValue;
void  vision_usart_Init()
{
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
//	StartUartReceive();
//__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3, 1150);
	
}






/* 初始化数组 */
void InitArrays(void)
{
    for (int i = 0; i < BOX_COUNT ; i++)
    {
        platform_num[i] = -1;
    }
}

/* 启动串口发送 */
void StartUartTransmit(void)
{
	
	 
	start_test[1]=data_order_number;
//	HAL_UART_Transmit_IT(&huart10, start_test, FRAME_LENGTH);
//	osDelay(100);
	if(sign_transmit==0){

	HAL_UART_Transmit(&huart10, start_test, FRAME_LENGTH,100);
				test_num++;
	

	}
	__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_3, 2000);

//	if(sign_transmit ==0)
//	{		
//		while(1){
//	
//		(100);}
//	}
}

/* 启动串口接收 */
void StartUartReceive(void)
{
    InitArrays();
    HAL_UARTEx_ReceiveToIdle_DMA(&huart10, Start_communication_ry, sizeof(g_uartReceiveBuf));

//	__HAL_DMA_DISABLE_IT(&hdma_usart10_rx, DMA_IT_HT);
	
	
}
//关闭串口接受，输出
void StopUart_TR()
{
HAL_UART_DMAStop(&huart10);  // 停止DMA传输
//HAL_UART_AbortReceive_DMA(&huart10);  // 中止DMA接收
}


/* 解析接收到的数据 */
int ParseData(uint8_t rawData)
{
   if (rawData & 0x80)
    { // 最高位=1，为纸垛数字
        return ((rawData >> 1) & 0x3F);
    }
    else
    { // 最高位=0，为箱子数字
        return ((rawData >> 1) & 0x3F);
    }
}

/* 判断是否为箱子数据 */
int IsBoxData(uint8_t data)
{
    return !(data & 0x80);
}

/* 判断是否为纸垛数据 */
int IsPileData(uint8_t data)
{
    return (data & 0x80);
}

/* 计算字节中1的个数（奇偶校验用） */
int CountOnes(uint8_t byte)
{
    int count = 0;
    while (byte)
    {
        count += byte & 0x01;
        byte >>= 1;
    }
    return count;
}

/* 奇偶校验 */
int CheckParity(void)
{
    uint8_t parityBit = g_uartReceiveBuf[2] & 0x01;
    uint8_t dataBits = (g_uartReceiveBuf[2] & 0x7F) >> 1;
    return (CountOnes(dataBits) % 2) == parityBit;
}

/* 帧数据校验 */
int Frame_Validation(void)
{
    if (g_uartReceiveBuf[0] == FRAME_HEADER && g_uartReceiveBuf[FRAME_LENGTH - 1] == FRAME_TERMINATOR) // 检查帧头和帧尾
    {
        if (CheckParity()) // 校验通过
        {
            return 1;
        }
        else
        {
            return 0;
        }
    }
    else
    {
        return 0;
    }
}

/* 发送响应帧 */
void Send_Response(uint8_t seq, uint8_t cmd_type)
{
    uint8_t response_frame[] = {FRAME_HEADER, seq, cmd_type, FRAME_TERMINATOR};
    HAL_UART_Transmit(&huart10, response_frame, 4,10);
		sign_time_start=0;
}

//void Process_Valid_Data() // 处理有效的数据
//{
//    if (data_order_number == g_uartReceiveBuf[1])
//    { // 通过第二位判断当前接受的数据是否对应，防止丢包
//        
//        uint8_t receivedData = g_uartReceiveBuf[2];
//        uint8_t parsedValue = ParseData(receivedData);

//        if (IsBoxData(receivedData)) // 处理箱子数据
//        {
//            if (g_boxReceiveIndex < BOX_CNT-3)
//            {
//                platform_num[g_boxReceiveIndex] = parsedValue;
//                g_boxReceiveIndex++;
//            }
//			else
//			{	
//			    platform_num[BOX_CNT-g_boxReceiveIndex+2] = parsedValue;
//				g_boxReceiveIndex++;
//			}
//        }
//        else if (IsPileData(receivedData) && g_pileReceiveCount < BOX_COUNT) // 处理纸垛数据
//        { 
//					goal_num[g_pileReceiveCount] = parsedValue;//总的纸垛顺序列表
//					if(g_pileReceiveCount<4){
//						goal_forward_num[g_pileReceiveCount]=parsedValue;//底部的四个纸垛
//					}
//					if(g_pileReceiveCount>=4){
//					goal_side_num[g_pileReceiveCount-4]=parsedValue;//前面的两个纸垛
//					}
//           
//            g_pileReceiveCount++;
//        }
//        
//        Send_Response(data_order_number+1, CMD_ACK); // 发送ACK确
//				debug[2]=parsedValue;
//				//osDelay(100);
////				HAL_UART_Transmit_DMA(&huart10,debug,4);
//				data_order_number++;
//    }
//    else
//    {
//        Send_Response(data_order_number, CMD_NACK); // 发送NACK
//			HAL_UARTEx_ReceiveToIdle_DMA(&huart10, g_uartReceiveBuf, sizeof(g_uartReceiveBuf));
//    }
//}
void Timeout_handle(){
	
osDelay(500);
	if(sign_transmit==1){
		Send_Response(data_order_number, CMD_NACK); // 超时重发
			HAL_UARTEx_ReceiveToIdle_DMA(&huart10, g_uartReceiveBuf, sizeof(g_uartReceiveBuf));
	}
		
}

/* 串口接收完成回调 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
		sign_time=0;
    static uint32_t last_receive_time = 0;
    if(sign_transmit == 0){
    if (huart == &huart10 && Start_communication_ry[0] == FRAME_HEADER &&Start_communication_ry[1] == start_test[1] && Start_communication_ry[3] == FRAME_TERMINATOR )
    {  
 sign_time_start=1;
        sign_transmit = 1;
        last_receive_time = HAL_GetTick();
				HAL_UARTEx_ReceiveToIdle_DMA(&huart10, g_uartReceiveBuf, sizeof(g_uartReceiveBuf));
			
    }
		else{
			HAL_UART_Transmit_DMA(&huart10, start_test, FRAME_LENGTH);
			HAL_UARTEx_ReceiveToIdle_DMA(&huart10, Start_communication_ry, sizeof(Start_communication_ry));
			
		}
		return;
	}
		if(sign_transmit == 1){
    if (huart == &huart10 && Size == FRAME_LENGTH )
    {
        if(Frame_Validation())
        {
            last_receive_time = HAL_GetTick();
//            Process_Valid_Data();
					sign_time_start=0;
					start_test[1]++;
					sign_transmit = 0;
					HAL_UARTEx_ReceiveToIdle_DMA(&huart10, Start_communication_ry, sizeof(Start_communication_ry));
        }
        else
        {
            Send_Response(data_order_number, CMD_NACK); // 校验失败发送NACK
					HAL_UARTEx_ReceiveToIdle_DMA(&huart10, g_uartReceiveBuf, sizeof(g_uartReceiveBuf));
        }
    }
    // 超时处理
//			else if (HAL_GetTick() - last_receive_time > TIMEOUT_MS)
//			{
//					Send_Response(data_order_number, CMD_NACK); // 超时重发
//				HAL_UARTEx_ReceiveToIdle_DMA(&huart10, g_uartReceiveBuf, sizeof(g_uartReceiveBuf));
//			}
	}
    // 重新启动接收
		/*
		HAL_UART_Transmit_DMA(&huart10,&g_uartReceiveBuf[0],1);
		HAL_UART_Transmit_DMA(&huart10,&g_uartReceiveBuf[1],1);
		HAL_UART_Transmit_DMA(&huart10,&g_uartReceiveBuf[2],1);
		HAL_UART_Transmit_DMA(&huart10,&g_uartReceiveBuf[3],1);
	*/
		
   //HAL_UARTEx_ReceiveToIdle_DMA(&huart10, g_uartReceiveBuf, sizeof(g_uartReceiveBuf));
    __HAL_DMA_DISABLE_IT(&hdma_usart10_rx, DMA_IT_HT);
}
void vision_handle()
{   
//	for (int cnt = 0;cnt < 10;cnt ++)
	StartUartTransmit();
//	osDelay(10);
}