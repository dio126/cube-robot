#include "stm32f10x.h"                  // Device header
#include "Delay.h"

#define xf 32
int laint=0,raint=0;

void ZDTMotor_Init(void)
{
  	GPIO_InitTypeDef GPIO_InitStructure;
		
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
		
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0|GPIO_Pin_1|GPIO_Pin_2|GPIO_Pin_3;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

}

void lArm(int dir,int angle,int speed,int accsp)
{
		int accel,n,lim;
		accel=100-speed;
		lim=accel;
		n=0;
		if(dir)
		{
				GPIO_ResetBits(GPIOA, GPIO_Pin_0);

		}
		else
		{
				GPIO_SetBits(GPIOA, GPIO_Pin_0);
		}
		for (int i = 0; i < angle/9*5*xf; i++)		//几细分就乘几
    {
        // 发送一个脉冲
        GPIO_SetBits(GPIOA, GPIO_Pin_1);
        Delay_us(speed+accel);
        GPIO_ResetBits(GPIOA, GPIO_Pin_1);
        Delay_us(speed+accel);
				n++;
				if(n%accsp==0&&accel>0&&n<=accsp*lim)
				{
						accel--;
				}
				
				if(n>angle/9*5*xf-accsp*lim&&accel<100&&n%accsp==0)
				{
					accel++;
				}
    }
}

void rArm(int dir,int angle,int speed,int accsp)
{
		int accel,n,lim;
		accel=100-speed;
		lim=accel;
		n=0;
		if(dir)
		{
				GPIO_ResetBits(GPIOA, GPIO_Pin_2);

		}
		else
		{
				GPIO_SetBits(GPIOA, GPIO_Pin_2);
		}
		for (int i = 0; i < angle/9*5*xf; i++)		//几细分就乘几
    {
        // 发送一个脉冲
        GPIO_SetBits(GPIOA, GPIO_Pin_3);
        Delay_us(speed+accel);
        GPIO_ResetBits(GPIOA, GPIO_Pin_3);
        Delay_us(speed+accel);
				n++;
				if(n%accsp==0&&accel>0&&n<=accsp*lim)
				{
						accel--;
				}
				
				if(n>angle/9*5*xf-accsp*lim&&accel<100&&n%accsp==0)
				{
					accel++;
				}
    }
}

void LArm(int d,int an,int sp,int ac)
{
	if(d)
	{
		if(laint>180)
		{
			lArm(0,360-an,sp,ac);
			laint=laint-(360-an);
		}
		else
		{
			lArm(d,an,sp,ac);
			laint=laint+an;
		}
	}
	else
	{
		if(laint<-180)
		{
			lArm(1,360-an,sp,ac);
			laint=laint+(360-an);
		}
		else
		{
			lArm(d,an,sp,ac);
			laint=laint-an;
		}
	}
}

void RArm(int d,int an,int sp,int ac)
{
	if(d)
	{
		if(raint>180)
		{
			rArm(0,360-an,sp,ac);
			raint=raint-(360-an);
		}
		else
		{
			rArm(d,an,sp,ac);
			raint=raint+an;
		}
	}
	else
	{
		if(raint<-180)
		{
			rArm(1,360-an,sp,ac);
			raint=raint+(360-an);
		}
		else
		{
			rArm(d,an,sp,ac);
			raint=raint-an;
		}
	}
}







