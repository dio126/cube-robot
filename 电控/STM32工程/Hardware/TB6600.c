#include "stm32f10x.h"                  // Device header
#include "Delay.h"

#define xf 32
#define ex 0

void TB6600_Init(void)
{
  	GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
		
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_4|GPIO_Pin_5|GPIO_Pin_6|GPIO_Pin_7;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

}

void LClamp(int dir,int angle,int speed,int accsp)
{
		int accel,n,lim;
		int an;
		an=0;
		accel=100-speed;
		lim=accel;
		n=0;
		if(dir)
		{
				
				GPIO_ResetBits(GPIOA, GPIO_Pin_4);
				an=angle+ex;
				
		}
		else
		{
				GPIO_SetBits(GPIOA, GPIO_Pin_4);
				an=angle;
		}
		for (int i = 0; i < an/9*5*xf; i++)		//几细分就乘几
    {
        // 发送一个脉冲
        GPIO_SetBits(GPIOA, GPIO_Pin_5);
        Delay_us(speed+accel);
        GPIO_ResetBits(GPIOA, GPIO_Pin_5);
        Delay_us(speed+accel);
				n++;
				if(n%accsp==0&&accel>0&&n<=accsp*lim)
				{
						accel--;
				}
				
				if(n>an/9*5*xf-accsp*lim&&accel<100&&n%accsp==0)
				{
					accel++;
				}
    }
}

void RClamp(int dir,int angle,int speed,int accsp)
{
		int accel,n,lim;
		int an;
		accel=100-speed;
		lim=accel;
		n=0;
		if(dir)
		{
				
				GPIO_ResetBits(GPIOA, GPIO_Pin_6);
				
				an=angle+ex;
		}
		else
		{
				GPIO_SetBits(GPIOA, GPIO_Pin_6);
				an=angle;
		}
		for (int i = 0; i < an/9*5*xf; i++)		//几细分就乘几
    {
        // 发送一个脉冲
        GPIO_SetBits(GPIOA, GPIO_Pin_7);
        Delay_us(speed+accel);
        GPIO_ResetBits(GPIOA, GPIO_Pin_7);
        Delay_us(speed+accel);
				n++;
				if(n%accsp==0&&accel>0&&n<=accsp*lim)
				{
						accel--;
				}
				
				if(n>an/9*5*xf-	accsp*lim&&accel<100&&n%accsp==0)
				{
					accel++;
				}
    }
}





