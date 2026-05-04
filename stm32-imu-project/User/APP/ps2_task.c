/**
  *********************************************************************
  * @file      ps2_task.c/h
  * @brief     该任务是读取并处理ps2手柄传来的遥控数据，
	*            将遥控数据转化为期望的速度、期望的转角、期望的腿长等
  * @note       
  * @history
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  *********************************************************************
  */
	
#include "ps2_task.h"
#include "cmsis_os.h"

ps2data_t ps2data;

uint16_t Handkey;	// 按键值读取，零时存储。
uint8_t Comd[2]={0x01,0x42};	//开始命令。请求数据
uint8_t Data[9]={0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00}; //数据存储数组
uint16_t MASK[]={
    PSB_SELECT,
    PSB_L3,
    PSB_R3 ,
    PSB_START,
    PSB_PAD_UP,
    PSB_PAD_RIGHT,
    PSB_PAD_DOWN,
    PSB_PAD_LEFT,
    PSB_L2,
    PSB_R2,
    PSB_L1,
    PSB_R1 ,
    PSB_GREEN,
    PSB_RED,
    PSB_BLUE,
    PSB_PINK
	};	//按键值与按键名


extern chassis_t chassis_move;
extern INS_t INS;
uint32_t PS2_TIME=10;//ps2手柄任务周期是10ms
void pstwo_task(void)
{		
	PS2_SetInit();

   while(1)
	 {
		 if(Data[1]!=0x73)
		 {
		  PS2_SetInit();
//			directional_filter_init(127); 
		 }

		 PS2_data_read(&ps2data);//读数据
		 PS2_data_process(&ps2data,&chassis_move,(float)PS2_TIME/1000.0f);//处理数据，设置期望数据

	   osDelay(PS2_TIME);
	 }
}

//向手柄发送命令
void PS2_Cmd(uint8_t CMD)
{
	volatile uint16_t ref=0x01;
	Data[1] = 0;
	for(ref=0x01;ref<0x0100;ref<<=1)
	{
		if(ref&CMD)
		{
			HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_SET);                   //输出一位控制位 DO_H;
		}
		else HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_RESET);//DO_L

		HAL_GPIO_WritePin(GPIOE, GPIO_PIN_13, GPIO_PIN_SET);                        //时钟拉高
		DWT_Delay(0.000005f);
		HAL_GPIO_WritePin(GPIOE, GPIO_PIN_13, GPIO_PIN_RESET);
		DWT_Delay(0.000005f);
		HAL_GPIO_WritePin(GPIOE, GPIO_PIN_13, GPIO_PIN_SET);
		if(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0))
			Data[1] = ref|Data[1];
	}
	DWT_Delay(0.000016f); 
}

/**************************************************************************
Function: Read the control of the ps2 handle
Input   : none
Output  : none
函数功能：读取PS2手柄的控制量
入口参数：无
返回  值：无
**************************************************************************/	
// 塔克官方例程移植过来的读取函数
static uint8_t PS2_ReadWriteData(uint8_t cmd)
{
	volatile uint8_t res = 0;
	volatile uint8_t ref;
	
	// 写入命令，并读取一个1字节数据
	for(ref = 0x01; ref > 0x00; ref <<= 1)
	{
		// 输出一位数据
		if(ref & cmd)
			DO_H();    // 原来是 CMD_H()
		else
			DO_L();    // 原来是 CMD_L()
		
		CLK_L();
		DWT_Delay(0.000016f);  // 16us延迟，替换原来的 AX_Delayus(16)
		
		// 读取一位数据
		if(DI())
			res |= ref; 
		
		CLK_H();
		DWT_Delay(0.000016f);  // 16us延迟，替换原来的 AX_Delayus(16)		
	}

	// 返回读出数据
    return res;	
}

uint8_t reve_flag=0;
void PS2_data_read(ps2data_t *data)
{
	

	
  //读取按键键值
	data->key=PS2_DataKey(); //读取按键键值

  //读取左边遥感X轴方向的模拟量	
	data->lx=PS2_AnologData(PSS_LX); 

  //读取左边遥感Y轴方向的模拟量	
	data->ly=PS2_AnologData(PSS_LY);

  //读取右边遥感X轴方向的模拟量  
	data->rx=PS2_AnologData(PSS_RX);

  //读取右边遥感Y轴方向的模拟量  
	data->ry=PS2_AnologData(PSS_RY);

	
		
	if((data->ry<=255&&data->ry>192)||(data->ry<64&&data->ry>=0))
	{
	  data->rx=128;
	}
	if((data->rx<=255&&data->rx>192)||(data->rx<64&&data->rx>=0))
	{
	  data->ry=127;
	}
}

extern vmc_leg_t right;			
extern vmc_leg_t left;	
void PS2_data_process(ps2data_t *data,chassis_t *chassis,float dt)
{   
//		// 对右摇杆X轴滤波
//    data->rx = (int16_t)directional_adaptive_filter((float)data->rx, 128.0f);
//    // 对右摇杆Y轴滤波
//    data->ry = (int16_t)directional_adaptive_filter((float)data->ry, 127.0f);
	
	if(data->last_key!=4&&data->key==4&&chassis->start_flag==0) 
	{
		//手柄上的Start按键被按下
		chassis->start_flag=1;
		chassis->recover_flag=0;
		chassis->recover_timer=0;
	}
	else if(data->last_key!=4&&data->key==4&&chassis->start_flag==1) 
	{
		//手柄上的Start按键被按下
		chassis->start_flag=0;
		chassis->recover_num=0;
	}
 if(chassis->recover_flag==0
			&&chassis->jump_lock==0//排除跳跃状态
			&&((chassis->myPithR<((-3.1415926f)/4.0f)&&chassis->myPithR>((-3.1415926f)/2.0f))
		  ||(chassis->myPithR>(3.1415926f/4.0f)&&chassis->myPithR<(3.1415926f/2.0f))))
		{
		  chassis->recover_flag=1;//需要自起
			chassis->leg_set=0.08f;//原始腿长
			chassis->recover_timer = 0; // 重置计时器
		}

  if(data->last_key!=1&&data->key==1&&chassis->prejump_flag==0&&chassis->start_flag==1) 
	{
		//手柄上的select按键按一次置1
		chassis->prejump_flag=1;//预跳跃标志置1
	}
	else if(data->last_key!=1&&data->key==1&&chassis->prejump_flag==1) 
	{
		//手柄上的select按键再按一次置0
		chassis->prejump_flag=0;
	}
	
	if(data->last_key!=5&&data->key==5&&chassis->prejump_flag==1&&chassis->jump_flag==0&&chassis->jump_flag2==0) 
	{
		//手柄上的左边的上下左右键的上按键被按下，开启跳跃
		//只有当预跳跃标志置1，按下这个键才能开启跳跃
		chassis->jump_flag=1;
		chassis->jump_flag2=1;
		chassis->jump_lock=1;//开启跳跃锁
	}

	data->last_key=data->key;
  
	
	if(chassis->start_flag==1)
	{//启动
		chassis->v_set=((float)(data->ry-127))*(-0.008f);//往前大于0
	  chassis->x_set=chassis->x_set+chassis->v_set*dt;
    			
		chassis->turn_set=chassis->turn_set+(data->rx-128)*(-0.0005f);//往右大于0
	  
		chassis->roll_set=chassis->roll_set+((float)(data->lx-128))*(-0.00007f);

		mySaturate(&chassis->roll_set,-0.30f,0.30f);	

		chassis->leg_set=chassis->leg_set+((float)(data->ly-127))*(-0.000016f); 
// 调试固定腿长下		
//		chassis->leg_set = 0.075f;
//end
		mySaturate(&chassis->leg_set,0.071f,0.20f);

		if(fabsf(chassis->last_leg_set-chassis->leg_set)>0.0001f)
		{//遥控器控制腿长在变化
			right.leg_flag=1;	//为1标志着遥控器在控制腿长伸缩，根据这个标志可以不进行离地检测，因为当腿长在主动伸缩时，离地检测会误判为离地了
      left.leg_flag=1;	 			
		}
		chassis->last_leg_set=chassis->leg_set;
	} 
	else if(chassis->start_flag==0)
	{//关闭
	  chassis->v_set=0.0f;//清零
		chassis->x_set=chassis->x_filter;//保存
	  chassis->turn_set=chassis->total_yaw;//保存
	  chassis->leg_set=0.08f;//原始腿长
	  chassis->roll_set=0.0f; 
	}
	
	if(data->key==9)
	{
	  chassis->roll_set=0.0f;									
	}
		
}


//判断是否为红灯模式,0x41=模拟绿灯，0x73=模拟红灯
//返回值；0，红灯模式
//		  其他，其他模式
// 判断是否为红灯模式,0x41=模拟绿灯，0x73=模拟红灯
uint8_t PS2_RedLight(void)
{
	CS_L();
	PS2_ReadWriteData(0x01);  // 开始命令
	uint8_t result = PS2_ReadWriteData(0x42);  // 请求数据
	CS_H();
	
	if(result == 0x73)   // 红灯模式
		return 0;
	else 
		return 1;        // 其他模式
}
// 使用官方方法的读取函数
void PS2_ReadData(void)
{
	uint8_t i;
	static uint8_t PS2_cmnd[9] = {0x01, 0x42, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
	
	// 使能手柄
	CS_L();
	
	// 读取PS2数据（官方方法）
	for(i = 0; i < 9; i++)
	{
		Data[i] = PS2_ReadWriteData(PS2_cmnd[i]);
	}
	
	// 关闭使能
	CS_H();
}

//对读出来的PS2的数据进行处理,只处理按键部分  
//只有一个按键按下时按下为0， 未按下为1
uint8_t PS2_DataKey()
{
	uint8_t index;

	PS2_ClearData();
	PS2_ReadData();

	Handkey=(Data[4]<<8)|Data[3];     //这是16个按键  按下为0， 未按下为1
	for(index=0;index<16;index++)
	{	    
		if((Handkey&(1<<(MASK[index]-1)))==0)
		return index+1;
	}
	return 0;          //没有任何按键按下
}

//得到一个摇杆的模拟量	 范围0~256
uint8_t PS2_AnologData(uint8_t button)
{
	return Data[button];
}

//清除数据缓冲区
void PS2_ClearData()
{
	uint8_t a;
	for(a=0;a<9;a++)
		Data[a]=0x00;
}

/******************************************************
Function:    void PS2_Vibration(u8 motor1, u8 motor2)
Description: 手柄震动函数，
Calls:		 void PS2_Cmd(u8 CMD);
Input: motor1:右侧小震动电机 0x00关，其他开
	   motor2:左侧大震动电机 0x40~0xFF 电机开，值越大 震动越大
******************************************************/
void PS2_Vibration(uint8_t motor1, uint8_t motor2)
{
	HAL_GPIO_WritePin(GPIOE, GPIO_PIN_9, GPIO_PIN_RESET);//CS_L
	DWT_Delay(0.000016f); 
  PS2_Cmd(0x01);  //开始命令
	PS2_Cmd(0x42);  //请求数据
	PS2_Cmd(0X00);
	PS2_Cmd(motor1);
	PS2_Cmd(motor2);
	PS2_Cmd(0X00);
	PS2_Cmd(0X00);
	PS2_Cmd(0X00);
	PS2_Cmd(0X00);
	HAL_GPIO_WritePin(GPIOE, GPIO_PIN_9, GPIO_PIN_SET);//CS_H
	DWT_Delay(0.000016f);  
}

//short poll
void PS2_ShortPoll(void)
{
	HAL_GPIO_WritePin(GPIOE, GPIO_PIN_9, GPIO_PIN_RESET);//CS_L
	DWT_Delay(0.000016f); 
	PS2_Cmd(0x01);  
	PS2_Cmd(0x42);  
	PS2_Cmd(0X00);
	PS2_Cmd(0x00);
	PS2_Cmd(0x00);
	HAL_GPIO_WritePin(GPIOE, GPIO_PIN_9, GPIO_PIN_SET);//CS_H
	DWT_Delay(0.000016f); 	
}

//进入配置
void PS2_EnterConfing(void)
{
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_9, GPIO_PIN_RESET);//CS_L
	DWT_Delay(0.000016f); 
	PS2_Cmd(0x01);  
	PS2_Cmd(0x43);  
	PS2_Cmd(0X00);
	PS2_Cmd(0x01);
	PS2_Cmd(0x00);
	PS2_Cmd(0X00);
	PS2_Cmd(0X00);
	PS2_Cmd(0X00);
	PS2_Cmd(0X00);
	HAL_GPIO_WritePin(GPIOE, GPIO_PIN_9, GPIO_PIN_SET);//CS_H
	DWT_Delay(0.000016f); 
}
//发送模式设置
void PS2_TurnOnAnalogMode(void)
{
	HAL_GPIO_WritePin(GPIOE, GPIO_PIN_9, GPIO_PIN_RESET);//CS_L
	PS2_Cmd(0x01);  
	PS2_Cmd(0x44);  
	PS2_Cmd(0X00);
	PS2_Cmd(0x01); //analog=0x01;digital=0x00  软件设置发送模式
	PS2_Cmd(0x03); //Ox03锁存设置，即不可通过按键“MODE”设置模式。
				   //0xEE不锁存软件设置，可通过按键“MODE”设置模式。
	PS2_Cmd(0X00);
	PS2_Cmd(0X00);
	PS2_Cmd(0X00);
	PS2_Cmd(0X00);
	HAL_GPIO_WritePin(GPIOE, GPIO_PIN_9, GPIO_PIN_SET);//CS_H
	DWT_Delay(0.000016f); 
}
//振动设置
void PS2_VibrationMode(void)
{
	HAL_GPIO_WritePin(GPIOE, GPIO_PIN_9, GPIO_PIN_RESET);//CS_L
	DWT_Delay(0.000016f); 
	PS2_Cmd(0x01);  
	PS2_Cmd(0x4D);  
	PS2_Cmd(0X00);
	PS2_Cmd(0x00);
	PS2_Cmd(0X01);
	HAL_GPIO_WritePin(GPIOE, GPIO_PIN_9, GPIO_PIN_SET);//CS_H
	DWT_Delay(0.000016f); 
}
//完成并保存配置
void PS2_ExitConfing(void)
{
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_9, GPIO_PIN_RESET);//CS_L
	DWT_Delay(0.000016f); 
	PS2_Cmd(0x01);  
	PS2_Cmd(0x43);  
	PS2_Cmd(0X00);
	PS2_Cmd(0x00);
	PS2_Cmd(0x5A);
	PS2_Cmd(0x5A);
	PS2_Cmd(0x5A);
	PS2_Cmd(0x5A);
	PS2_Cmd(0x5A);
	HAL_GPIO_WritePin(GPIOE, GPIO_PIN_9, GPIO_PIN_SET);//CS_H
	DWT_Delay(0.000016f); 
}

//手柄配置初始化
void PS2_SetInit(void)
{
	PS2_ShortPoll();
	PS2_ShortPoll();
	PS2_ShortPoll();
	PS2_EnterConfing();		//进入配置模式
	PS2_TurnOnAnalogMode();	//“红绿灯”配置模式，并选择是否保存
	//PS2_VibrationMode();	//开启震动模式
	PS2_ExitConfing();		//完成并保存配置
}




