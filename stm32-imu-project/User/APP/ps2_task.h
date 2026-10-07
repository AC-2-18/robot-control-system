/**
 * @file    ps2_task.h
 * @brief   PS2遥控输入与动作指令
 * 输入：GPIO模拟SPI读取的PS2按键与摇杆。
 * 输出：运动目标、启动/跳跃/自起状态及X键系统复位。
 * 调度/协作：每轮延时10ms；通信无效时尝试重新配置手柄。
 * 阅读约定：区域标题用于定位；参数、代码顺序及历史调试分支保持原样。
 */

#ifndef __PSTWO_TASK_H
#define __PSTWO_TASK_H

/* ==================== 依赖头文件 ==================== */

#include "main.h"
#include "chassisR_task.h"
#include "ins_task.h"
#include "directional_filter.h"

//These are our button constants

/* ==================== 参数与常量 ==================== */
#define PSB_SELECT 1
#define PSB_L3 2
#define PSB_R3 3
#define PSB_START 4
#define PSB_PAD_UP 5
#define PSB_PAD_RIGHT 6
#define PSB_PAD_DOWN 7
#define PSB_PAD_LEFT 8
#define PSB_L2 9
#define PSB_R2 10
#define PSB_L1 11
#define PSB_R1 12
#define PSB_GREEN 13
#define PSB_RED 14
#define PSB_BLUE 15
#define PSB_PINK 16

#define PSB_TRIANGLE 13
#define PSB_CIRCLE 14
#define PSB_CROSS 15
#define PSB_SQUARE 16

//#define WHAMMY_BAR		8

//These are stick values
#define PSS_RX 5 //右摇杆X轴数据
#define PSS_RY 6
#define PSS_LX 7
#define PSS_LY 8

// 替换原来的引脚定义，根据您的硬件连接修改
#define DI() HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) // 根据您的硬件，数据输入引脚
#define DO_H() HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_SET) // 命令位高
#define DO_L() HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_RESET) // 命令位低
#define CS_H() HAL_GPIO_WritePin(GPIOE, GPIO_PIN_9, GPIO_PIN_SET) // CS拉高
#define CS_L() HAL_GPIO_WritePin(GPIOE, GPIO_PIN_9, GPIO_PIN_RESET) // CS拉低
#define CLK_H() HAL_GPIO_WritePin(GPIOE, GPIO_PIN_13, GPIO_PIN_SET) // 时钟拉高
#define CLK_L() HAL_GPIO_WritePin(GPIOE, GPIO_PIN_13, GPIO_PIN_RESET) // 时钟拉低

/* ==================== 数据类型（字段布局保持不变） ==================== */
typedef struct
{
    int16_t key; //按键
    int16_t last_key; //上一次按键

    int16_t lx; //左边遥感X轴方向的模拟量
    int16_t ly; //左边遥感Y轴方向的模拟量
    int16_t rx; //右边遥感X轴方向的模拟量
    int16_t ry; //右边遥感Y轴方向的模拟量

} ps2data_t;

extern uint8_t Data[9];

/* ==================== 外部对象声明 ==================== */
extern uint16_t MASK[16];
extern uint16_t Handkey;

/* ==================== 函数接口 ==================== */
extern void PS2_data_read(ps2data_t *data);
extern void PS2_data_process(ps2data_t *data, chassis_t *chassis, float dt);

uint8_t PS2_RedLight(void); //判断是否为红灯模式
void PS2_ReadData(void); //读手柄数据
void PS2_Cmd(uint8_t CMD); //向手柄发送命令
uint8_t PS2_DataKey(void); //按键值读取
uint8_t PS2_AnologData(uint8_t button); //得到一个摇杆的模拟量
void PS2_ClearData(void); //清除数据缓冲区
void PS2_Vibration(uint8_t motor1, uint8_t motor2); //振动设置motor1  0xFF开，其他关，motor2  0x40~0xFF

void PS2_EnterConfing(void); //进入配置
void PS2_TurnOnAnalogMode(void); //发送模拟量
void PS2_VibrationMode(void); //振动设置
void PS2_ExitConfing(void); //完成配置
void PS2_SetInit(void); //配置初始化

extern void pstwo_task(void);

#endif
