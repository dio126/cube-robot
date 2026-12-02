#include "stm32f10x.h"                  // Device header

#include "Delay.h"

// 初始化 DIR 和 STEP 引脚
void LArm_Init(void)		//LArm初始化
{
    GPIO_InitTypeDef GPIO_InitStructure;

    // 使能 GPIOA 时钟
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    // 配置 DIR STEP 引脚(PA0 PA1)
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0|GPIO_Pin_1;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
}

void LClamp_Init(void)		//LClamp初始化
{
    GPIO_InitTypeDef GPIO_InitStructure;

    // 使能 GPIOA 时钟
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    // 配置 DIR STEP 引脚(PA4 PA5)
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_4|GPIO_Pin_5;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
}

void RClamp_Init(void)		//RArm初始化
{
    GPIO_InitTypeDef GPIO_InitStructure;

    // 使能 GPIOA 时钟
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    // 配置 DIR STEP 引脚(PA12 PA11)
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11|GPIO_Pin_12;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
}

void RArm_Init(void)		//RClamp初始化
{
    GPIO_InitTypeDef GPIO_InitStructure;

    // 使能 GPIOA 时钟
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    // 配置 DIR STEP 引脚(PB15 PB14)
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_14|GPIO_Pin_15;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);
}

//细分
void StepMotor_ms(int xf)
{
		GPIO_InitTypeDef GPIO_InitStructure;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

		GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2|GPIO_Pin_3|GPIO_Pin_6|GPIO_Pin_7;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
		
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

		GPIO_InitStructure.GPIO_Pin = GPIO_Pin_12|GPIO_Pin_13|GPIO_Pin_10|GPIO_Pin_11;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);
		switch(xf)
		{
		case 8:{GPIO_ResetBits(GPIOA, GPIO_Pin_2);GPIO_ResetBits(GPIOA, GPIO_Pin_3);
						GPIO_ResetBits(GPIOA, GPIO_Pin_6);GPIO_ResetBits(GPIOA, GPIO_Pin_7);
						GPIO_ResetBits(GPIOB, GPIO_Pin_11);GPIO_ResetBits(GPIOB, GPIO_Pin_10);
						GPIO_ResetBits(GPIOB, GPIO_Pin_13);GPIO_ResetBits(GPIOB, GPIO_Pin_12);}
		case 16:{GPIO_SetBits(GPIOA, GPIO_Pin_2);GPIO_SetBits(GPIOA, GPIO_Pin_3);
						 GPIO_SetBits(GPIOA, GPIO_Pin_6);GPIO_SetBits(GPIOA, GPIO_Pin_7);
						 GPIO_SetBits(GPIOB, GPIO_Pin_11);GPIO_SetBits(GPIOB, GPIO_Pin_10);
						 GPIO_SetBits(GPIOB, GPIO_Pin_13);GPIO_SetBits(GPIOB, GPIO_Pin_12);}
		case 32:{GPIO_SetBits(GPIOA, GPIO_Pin_2);GPIO_ResetBits(GPIOA, GPIO_Pin_3);
						 GPIO_SetBits(GPIOA, GPIO_Pin_6);GPIO_ResetBits(GPIOA, GPIO_Pin_7);
						 GPIO_SetBits(GPIOB, GPIO_Pin_11);GPIO_ResetBits(GPIOB, GPIO_Pin_10);
						 GPIO_SetBits(GPIOB, GPIO_Pin_13);GPIO_ResetBits(GPIOB, GPIO_Pin_12);}
		case 64:{GPIO_ResetBits(GPIOA, GPIO_Pin_2);GPIO_SetBits(GPIOA, GPIO_Pin_3);
						 GPIO_ResetBits(GPIOA, GPIO_Pin_6);GPIO_SetBits(GPIOA, GPIO_Pin_7);
						 GPIO_ResetBits(GPIOB, GPIO_Pin_11);GPIO_SetBits(GPIOB, GPIO_Pin_10);
						 GPIO_ResetBits(GPIOB, GPIO_Pin_13);GPIO_SetBits(GPIOB, GPIO_Pin_12);}
		
		}

}




//dir:方向,0逆时针转1顺时针转
//angle:转动角度
//speed:转动速度
void LArm_Move(int dir,int angle,int speed)
{
		if(dir)
		{
				GPIO_SetBits(GPIOA, GPIO_Pin_0);
				GPIO_SetBits(GPIOA, GPIO_Pin_4);
		}
		else
		{
				GPIO_ResetBits(GPIOA, GPIO_Pin_0);
				GPIO_ResetBits(GPIOA, GPIO_Pin_4);
		}
		for (int i = 0; i < angle/9*5*64; i++)		//几细分就乘几
    {
        // 发送一个脉冲
        GPIO_SetBits(GPIOA, GPIO_Pin_1);
				GPIO_SetBits(GPIOA, GPIO_Pin_5);
        Delay_us(speed);
        GPIO_ResetBits(GPIOA, GPIO_Pin_1);
				GPIO_ResetBits(GPIOA, GPIO_Pin_5);
        Delay_us(speed);
    }
}

void LClamp_Move(int dir,int angle,int speed)
{
		if(dir)
		{
				GPIO_SetBits(GPIOA, GPIO_Pin_4);
		}
		else
		{
				GPIO_ResetBits(GPIOA, GPIO_Pin_4);
		}
		for (int i = 0; i < angle/9*5*64; i++)		//几细分就乘几
    {
        // 发送一个脉冲
        GPIO_SetBits(GPIOA, GPIO_Pin_5);
        Delay_us(speed);
        GPIO_ResetBits(GPIOA, GPIO_Pin_5);
        Delay_us(speed);
    }
}

void RClamp_Move(int dir,int angle,int speed)
{
		if(dir)
		{
				GPIO_SetBits(GPIOA, GPIO_Pin_12);
		}
		else
		{
				GPIO_ResetBits(GPIOA, GPIO_Pin_12);
		}
		for (int i = 0; i < angle/9*5*64; i++)		//几细分就乘几
    {
        // 发送一个脉冲
        GPIO_SetBits(GPIOA, GPIO_Pin_11);
        Delay_us(speed);
        GPIO_ResetBits(GPIOA, GPIO_Pin_11);
        Delay_us(speed);
    }
}

void RArm_Move(int dir,int angle,int speed)
{
		if(dir)
		{
				GPIO_SetBits(GPIOB, GPIO_Pin_15);
				GPIO_SetBits(GPIOA, GPIO_Pin_12);
		}
		else
		{
				GPIO_ResetBits(GPIOB, GPIO_Pin_15);
				GPIO_ResetBits(GPIOA, GPIO_Pin_12);
		}
		for (int i = 0; i < angle/9*5*64; i++)		//几细分就乘几
    {
        // 发送一个脉冲
        GPIO_SetBits(GPIOB, GPIO_Pin_14);
				GPIO_SetBits(GPIOA, GPIO_Pin_11);
        Delay_us(speed);
        GPIO_ResetBits(GPIOB, GPIO_Pin_14);
				GPIO_ResetBits(GPIOA, GPIO_Pin_11);
        Delay_us(speed);
    }
}



