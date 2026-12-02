#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "OLED.h"
#include "Servo.h"
#include "Key.h"
#include "StepMotor.h"
#include "string.h"
#include "stdio.h"
#include "Serial.h"
#include "TB6600.h"
#include "ZDTMotor.h"
#include "Encoder.h"
#include "Timer.h"


#define	speed 50
#define acc 10
#define angle 180 

int Cube_Cond=1,Arm_Cond=0,FirstMove=0;//左0右1

char Solution[50];

void Lop(char kind);
void Rop(char kind);
void oper(char k);
void MoveF(char f);
void CCRef(int x,int An);
void SolRef(char Solu[],int i);

/*
int aaa;
int Key;
int main(void)
{
	ZDTMotor_Init();//0逆时针1顺时针
	TB6600_Init();//0松开1夹紧
	Key_Init();
	Encoder_Init();
	Timer_Init();
	
	
	
	
	while(1)
	{
		
		Key=Key_GetNum();
		if(Key==1)
		{
			LClamp(0,90,speed,acc);
		}
		if(Key==2)
		{
			LClamp(1,90,speed,acc);
		}
		if(Key==3)
		{
			RClamp(0,90,speed,acc);
		}
		if(Key==4)
		{
			RClamp(1,90,speed,acc);
		}
		
		
		
		if(aaa>0)
		{
			LClamp(1,aaa*3,speed,acc);
		}
		if(aaa<0)
		{
			LClamp(0,-aaa*3,speed,acc);
		}
		
		
	}
}

void TIM2_IRQHandler(void)
{
	if(TIM_GetITStatus(TIM2,TIM_IT_Update) == SET)
	{
		aaa=Encoder_Get();
		TIM_ClearITPendingBit(TIM2,TIM_IT_Update);
	}
}
*/


int main()
{
	ZDTMotor_Init();//0逆时针1顺时针
	TB6600_Init();//0松开1夹紧
	Serial_Init();//串口初始化
	
	Key_Init();
	int Key;
	
	int L,i;
	
	strcpy(Solution,"");//F1R2U0F1L2B1R2F1U0L0B2R1D2L2D0R0D2F1B1
			L=strlen(Solution);
			
//			LClamp(1,18,speed,acc);
//			RClamp(1,18,speed,acc);
			
			for(i=0;i<L;i+=2)
			{
				MoveF(Solution[i]);
				SolRef(Solution,i+2);
				oper(Solution[i+1]);
			}
			
			
			
	while(1)
	{
		if(Serial_RxFlag==1)
		{
			strcpy(Solution, Serial_RxPacket);
			L=strlen(Solution);
			
			LClamp(1,54,speed,acc);
			RClamp(1,54,speed,acc);
			
			for(i=0;i<L;i+=2)
			{
				MoveF(Solution[i]);
				SolRef(Solution,i+2);
				oper(Solution[i+1]);
			}
			
			LClamp(0,54,speed,acc);
			RClamp(0,54,speed,acc);
		}
		
		
		
		Key=Key_GetNum();
		if(Key==1)
		{
			LClamp(0,18,speed,acc);
		}
		if(Key==2)
		{
			LClamp(1,18,speed,acc);
		}
		if(Key==3)
		{
			RClamp(0,18,speed,acc);
		}
		if(Key==4)
		{
			RClamp(1,18,speed,acc);
		}
	}
}



void Lop(char kind)
{
	if(Arm_Cond==0)
	{
		switch(kind)
		{
		case '0':{LArm(1,90,speed,acc);Arm_Cond=7;break;}
		case '1':{LArm(0,90,speed,acc);Arm_Cond=7;break;}
		case '2':{LArm(0,180,speed,acc);Arm_Cond=0;break;}
		}
	}
	else if(Arm_Cond==7)
	{
		switch(kind)
		{
		case '0':{LArm(1,90,speed,acc);Arm_Cond=0;break;}
		case '1':{LArm(0,90,speed,acc);Arm_Cond=0;break;}
		case '2':{LArm(0,180,speed,acc);Arm_Cond=7;break;}
		}
	}
	
}
void Rop(char kind)
{
	if(Arm_Cond==0)
	{
		switch(kind)
		{
		case '0':{RArm(1,90,speed,acc);Arm_Cond=8;break;}
		case '1':{RArm(0,90,speed,acc);Arm_Cond=8;break;}
		case '2':{RArm(0,180,speed,acc);Arm_Cond=0;break;}
		}
	}
	else if(Arm_Cond==8)
	{
		switch(kind)
		{
		case '0':{RArm(1,90,speed,acc);Arm_Cond=0;break;}
		case '1':{RArm(0,90,speed,acc);Arm_Cond=0;break;}
		case '2':{RArm(0,180,speed,acc);Arm_Cond=8;break;}
		}
	}
	
}

void oper(char k)
{
	if(FirstMove)
	{
		switch(Arm_Cond){
			case 0:{Arm_Cond=0;Rop(k);break;}
			case 1:{LClamp(1,angle,speed,acc);Arm_Cond=0;Rop(k);break;}
			case 2:{RClamp(1,angle,speed,acc);Arm_Cond=0;Rop(k);break;}
			case 3:{LArm(1,90,speed,acc);LClamp(1,angle,speed,acc);Arm_Cond=0;Rop(k);break;}
			case 4:{RClamp(1,angle,speed,acc);Arm_Cond=8;Rop(k);break;}
			case 5:{LClamp(1,angle,speed,acc);Arm_Cond=8;Rop(k);break;}
			case 6:{RClamp(1,angle,speed,acc);LClamp(0,angle,speed,acc);LArm(1,90,speed,acc);LClamp(1,angle,speed,acc);Arm_Cond=0;Rop(k);break;}
			case 7:{LClamp(0,angle,speed,acc);LArm(1,90,speed,acc);LClamp(1,angle,speed,acc);Arm_Cond=0;Rop(k);break;}
			case 8:{Arm_Cond=8;Rop(k);break;}
		}
	}
	else 
	{
		switch(Arm_Cond){
			case 0:{Arm_Cond=0;Lop(k);break;}
			case 1:{LClamp(1,angle,speed,acc);Arm_Cond=0;Lop(k);break;}
			case 2:{RClamp(1,angle,speed,acc);Arm_Cond=0;Lop(k);break;}
			case 3:{LClamp(1,angle,speed,acc);Arm_Cond=7;Lop(k);break;}
			case 4:{RArm(0,90,speed,acc);RClamp(1,angle,speed,acc);Arm_Cond=0;Lop(k);break;}
			case 5:{LClamp(1,angle,speed,acc);RClamp(0,angle,speed,acc);RArm(0,90,speed,acc);RClamp(1,angle,speed,acc);Arm_Cond=0;Lop(k);break;}
			case 6:{RClamp(1,angle,speed,acc);Arm_Cond=7;Lop(k);break;}
			case 7:{Arm_Cond=7;Lop(k);break;}
			case 8:{RClamp(0,angle,speed,acc);RArm(0,90,speed,acc);RClamp(1,angle,speed,acc);Arm_Cond=0;Lop(k);break;}
		}
	}
}

void MoveF(char f)
{
	switch(f)
	{
	case 'F':{
		switch(Arm_Cond){
			case 0:{LClamp(0,angle,speed,acc);RArm(1,90,speed,acc);Arm_Cond=5;FirstMove=0;CCRef(1,90);break;}
			case 1:{RArm(1,90,speed,acc);Arm_Cond=5;FirstMove=0;CCRef(1,90);break;}
			case 2:{LArm(0,90,speed,acc);Arm_Cond=6;FirstMove=1;CCRef(0,270);break;}
			case 3:{LClamp(1,angle,speed,acc);RClamp(0,angle,speed,acc);LArm(0,90,speed,acc);Arm_Cond=2;FirstMove=1;CCRef(0,270);break;}
			case 4:{RClamp(1,angle,speed,acc);LClamp(0,angle,speed,acc);RArm(1,90,speed,acc);Arm_Cond=1;FirstMove=0;CCRef(1,90);break;}
			case 5:{RArm(1,90,speed,acc);Arm_Cond=1;FirstMove=0;CCRef(1,90);break;}
			case 6:{LArm(0,90,speed,acc);Arm_Cond=2;FirstMove=1;CCRef(0,270);break;}
			case 7:{RClamp(0,angle,speed,acc);LArm(0,90,speed,acc);Arm_Cond=2;FirstMove=1;CCRef(0,270);break;}
			case 8:{LClamp(0,angle,speed,acc);RArm(1,90,speed,acc);Arm_Cond=1;FirstMove=0;CCRef(1,90);break;}
			}
		break;
		}
	case 'B':{
		switch(Arm_Cond){
			case 0:{LClamp(0,angle,speed,acc);RArm(0,90,speed,acc);Arm_Cond=5;FirstMove=0;CCRef(1,270);break;}
			case 1:{RArm(0,90,speed,acc);Arm_Cond=5;FirstMove=0;CCRef(1,270);break;}
			case 2:{LArm(1,90,speed,acc);Arm_Cond=6;FirstMove=1;CCRef(0,90);break;}
			case 3:{LClamp(1,angle,speed,acc);RClamp(0,angle,speed,acc);LArm(1,90,speed,acc);Arm_Cond=2;FirstMove=1;CCRef(0,90);break;}
			case 4:{RClamp(1,angle,speed,acc);LClamp(0,angle,speed,acc);RArm(0,90,speed,acc);Arm_Cond=1;FirstMove=0;CCRef(1,270);break;}
			case 5:{RArm(0,90,speed,acc);Arm_Cond=1;FirstMove=0;CCRef(1,270);break;}
			case 6:{LArm(1,90,speed,acc);Arm_Cond=2;FirstMove=1;CCRef(0,90);break;}
			case 7:{RClamp(0,angle,speed,acc);LArm(1,90,speed,acc);Arm_Cond=2;FirstMove=1;CCRef(0,90);break;}
			case 8:{LClamp(0,angle,speed,acc);RArm(0,90,speed,acc);Arm_Cond=1;FirstMove=0;CCRef(1,270);break;}
			}
		break;
		}
	case 'U':{
		switch(Arm_Cond){
			case 0:{RClamp(0,angle,speed,acc);LArm(0,180,speed,acc);Arm_Cond=2;FirstMove=1;CCRef(0,180);break;}
			case 1:{LClamp(1,angle,speed,acc);RClamp(0,angle,speed,acc);LArm(0,180,speed,acc);Arm_Cond=2;FirstMove=1;CCRef(0,180);break;}
			case 2:{LArm(0,180,speed,acc);Arm_Cond=2;FirstMove=1;CCRef(0,180);break;}
			case 3:{LClamp(1,angle,speed,acc);RClamp(0,angle,speed,acc);LArm(0,180,speed,acc);Arm_Cond=6;FirstMove=1;CCRef(0,180);break;}
			case 4:{RArm(0,90,speed,acc);LArm(0,180,speed,acc);Arm_Cond=2;FirstMove=1;CCRef(0,180);break;}
			case 5:{LClamp(1,angle,speed,acc);RClamp(0,angle,speed,acc);RArm(0,90,speed,acc);LArm(0,180,speed,acc);Arm_Cond=2;FirstMove=1;CCRef(0,180);break;}
			case 6:{LArm(0,180,speed,acc);Arm_Cond=6;FirstMove=1;CCRef(0,180);break;}
			case 7:{RClamp(0,angle,speed,acc);LArm(0,180,speed,acc);Arm_Cond=6;FirstMove=1;CCRef(0,180);break;}
			case 8:{RClamp(0,angle,speed,acc);RArm(0,90,speed,acc);LArm(0,180,speed,acc);Arm_Cond=2;FirstMove=1;CCRef(0,180);break;}
			}
		break;
		}
	case 'D':{
		switch(Arm_Cond){
			case 0:{Arm_Cond=0;FirstMove=1;break;}
			case 1:{Arm_Cond=1;FirstMove=1;break;}
			case 2:{Arm_Cond=2;FirstMove=1;break;}
			case 3:{Arm_Cond=3;FirstMove=1;break;}
			case 4:{Arm_Cond=4;FirstMove=1;break;}
			case 5:{Arm_Cond=5;FirstMove=1;break;}
			case 6:{Arm_Cond=6;FirstMove=1;break;}
			case 7:{Arm_Cond=7;FirstMove=1;break;}
			case 8:{Arm_Cond=8;FirstMove=1;break;}
			}
		break;
		}
	case 'L':{
		switch(Arm_Cond){
			case 0:{Arm_Cond=0;FirstMove=0;break;}
			case 1:{Arm_Cond=1;FirstMove=0;break;}
			case 2:{Arm_Cond=2;FirstMove=0;break;}
			case 3:{Arm_Cond=3;FirstMove=0;break;}
			case 4:{Arm_Cond=4;FirstMove=0;break;}
			case 5:{Arm_Cond=5;FirstMove=0;break;}
			case 6:{Arm_Cond=6;FirstMove=0;break;}
			case 7:{Arm_Cond=7;FirstMove=0;break;}
			case 8:{Arm_Cond=8;FirstMove=0;break;}
			}
		break;
		}
	case 'R':{
		switch(Arm_Cond){
			case 0:{LClamp(0,angle,speed,acc);RArm(0,180,speed,acc);Arm_Cond=1;FirstMove=0;CCRef(1,180);break;}
			case 1:{RArm(0,180,speed,acc);Arm_Cond=1;FirstMove=0;CCRef(1,180);break;}
			case 2:{RClamp(1,angle,speed,acc);LClamp(0,angle,speed,acc);RArm(0,180,speed,acc);Arm_Cond=1;FirstMove=0;CCRef(1,180);break;}
			case 3:{LArm(1,90,speed,acc);RArm(0,180,speed,acc);Arm_Cond=1;FirstMove=0;CCRef(1,180);break;}
			case 4:{RArm(0,90,speed,acc);RClamp(1,angle,speed,acc);LClamp(0,angle,speed,acc);RArm(0,180,speed,acc);Arm_Cond=1;FirstMove=0;CCRef(1,180);break;}
			case 5:{RArm(0,180,speed,acc);Arm_Cond=5;FirstMove=0;CCRef(1,180);break;}
			case 6:{RClamp(1,angle,speed,acc);LClamp(0,angle,speed,acc);LArm(1,90,speed,acc);RArm(0,180,speed,acc);Arm_Cond=1;FirstMove=0;CCRef(1,180);break;}
			case 7:{LClamp(0,angle,speed,acc);LArm(1,90,speed,acc);RArm(0,180,speed,acc);Arm_Cond=1;FirstMove=0;CCRef(1,180);break;}
			case 8:{LClamp(0,angle,speed,acc);RArm(0,180,speed,acc);Arm_Cond=5;FirstMove=0;CCRef(1,180);break;}
			}
		break;
		}
	}
}

void CCRef(int x,int An)//0以左手为转轴1以右手为转轴,An表示顺转多少度
{
	if(x)
	{
		if(An==90)
		{
			if(Cube_Cond%4==0)
			{
				Cube_Cond=Cube_Cond-3;
			}
			else
			{
				Cube_Cond++;
			}
		}
		else if(An==180)
		{
			if((Cube_Cond-1)/2%2==0)
			{
				Cube_Cond=Cube_Cond+2;
			}
			else
			{
				Cube_Cond=Cube_Cond-2;
			}
		}
		else if(An==270)
		{
			if(Cube_Cond%4==1)
			{
				Cube_Cond=Cube_Cond+3;
			}
			else
			{
				Cube_Cond--;
			}
		}
		
	}
	else
	{
		if(An==90)
		{
			switch(Cube_Cond)
			{
			case 1:{Cube_Cond=17;break;}
			case 2:{Cube_Cond=6;break;}
			case 3:{Cube_Cond=21;break;}
			case 4:{Cube_Cond=16;break;}
			case 5:{Cube_Cond=20;break;}
			case 6:{Cube_Cond=10;break;}
			case 7:{Cube_Cond=22;break;}
			case 8:{Cube_Cond=4;break;}
			case 9:{Cube_Cond=19;break;}
			case 10:{Cube_Cond=14;break;}
			case 11:{Cube_Cond=23;break;}
			case 12:{Cube_Cond=8;break;}
			case 13:{Cube_Cond=18;break;}
			case 14:{Cube_Cond=2;break;}
			case 15:{Cube_Cond=24;break;}
			case 16:{Cube_Cond=12;break;}
			case 17:{Cube_Cond=11;break;}
			case 18:{Cube_Cond=7;break;}
			case 19:{Cube_Cond=3;break;}
			case 20:{Cube_Cond=15;break;}
			case 21:{Cube_Cond=9;break;}
			case 22:{Cube_Cond=13;break;}
			case 23:{Cube_Cond=1;break;}
			case 24:{Cube_Cond=5;break;}
			}
		}
		else if(An==180)
		{
			switch(Cube_Cond)
			{
			case 1:{Cube_Cond=11;break;}
			case 2:{Cube_Cond=10;break;}
			case 3:{Cube_Cond=9;break;}
			case 4:{Cube_Cond=12;break;}
			case 5:{Cube_Cond=15;break;}
			case 6:{Cube_Cond=14;break;}
			case 7:{Cube_Cond=13;break;}
			case 8:{Cube_Cond=16;break;}
			case 9:{Cube_Cond=3;break;}
			case 10:{Cube_Cond=2;break;}
			case 11:{Cube_Cond=1;break;}
			case 12:{Cube_Cond=4;break;}
			case 13:{Cube_Cond=7;break;}
			case 14:{Cube_Cond=6;break;}
			case 15:{Cube_Cond=5;break;}
			case 16:{Cube_Cond=8;break;}
			case 17:{Cube_Cond=23;break;}
			case 18:{Cube_Cond=22;break;}
			case 19:{Cube_Cond=21;break;}
			case 20:{Cube_Cond=24;break;}
			case 21:{Cube_Cond=19;break;}
			case 22:{Cube_Cond=18;break;}
			case 23:{Cube_Cond=17;break;}
			case 24:{Cube_Cond=20;break;}
			}
		}
		else if(An==270)
		{
			switch(Cube_Cond)
			{
			case 1:{Cube_Cond=23;break;}
			case 2:{Cube_Cond=14;break;}
			case 3:{Cube_Cond=19;break;}
			case 4:{Cube_Cond=8;break;}
			case 5:{Cube_Cond=24;break;}
			case 6:{Cube_Cond=2;break;}
			case 7:{Cube_Cond=18;break;}
			case 8:{Cube_Cond=12;break;}
			case 9:{Cube_Cond=21;break;}
			case 10:{Cube_Cond=6;break;}
			case 11:{Cube_Cond=17;break;}
			case 12:{Cube_Cond=16;break;}
			case 13:{Cube_Cond=22;break;}
			case 14:{Cube_Cond=10;break;}
			case 15:{Cube_Cond=20;break;}
			case 16:{Cube_Cond=4;break;}
			case 17:{Cube_Cond=1;break;}
			case 18:{Cube_Cond=13;break;}
			case 19:{Cube_Cond=9;break;}
			case 20:{Cube_Cond=5;break;}
			case 21:{Cube_Cond=3;break;}
			case 22:{Cube_Cond=7;break;}
			case 23:{Cube_Cond=11;break;}
			case 24:{Cube_Cond=15;break;}
			}
		}
		
	}
}


void SolRef(char Solu[],int i)
{
	switch(Cube_Cond)
	{
	case 1:{break;}
	case 2:{
		switch(Solu[i]){
		case 'F':{Solu[i]='L';break;}
		case 'B':{Solu[i]='R';break;}
		case 'U':{Solu[i]='U';break;}
		case 'D':{Solu[i]='D';break;}
		case 'R':{Solu[i]='F';break;}
		case 'L':{Solu[i]='B';break;}
		}
		break;
	}
	case 3:{
		switch(Solu[i]){
		case 'F':{Solu[i]='B';break;}
		case 'B':{Solu[i]='F';break;}
		case 'U':{Solu[i]='U';break;}
		case 'D':{Solu[i]='D';break;}
		case 'R':{Solu[i]='L';break;}
		case 'L':{Solu[i]='R';break;}
		}
		break;
	}
	case 4:{
		switch(Solu[i]){
		case 'F':{Solu[i]='R';break;}
		case 'B':{Solu[i]='L';break;}
		case 'U':{Solu[i]='U';break;}
		case 'D':{Solu[i]='D';break;}
		case 'R':{Solu[i]='B';break;}
		case 'L':{Solu[i]='F';break;}
		}
		break;
	}
	case 5:{
		switch(Solu[i]){
		case 'F':{Solu[i]='F';break;}
		case 'B':{Solu[i]='B';break;}
		case 'U':{Solu[i]='L';break;}
		case 'D':{Solu[i]='R';break;}
		case 'R':{Solu[i]='U';break;}
		case 'L':{Solu[i]='D';break;}
		}
		break;
	}
	case 6:{
		switch(Solu[i]){
		case 'F':{Solu[i]='L';break;}
		case 'B':{Solu[i]='R';break;}
		case 'U':{Solu[i]='B';break;}
		case 'D':{Solu[i]='F';break;}
		case 'R':{Solu[i]='U';break;}
		case 'L':{Solu[i]='D';break;}
		}
		break;
	}
	case 7:{
		switch(Solu[i]){
		case 'F':{Solu[i]='B';break;}
		case 'B':{Solu[i]='F';break;}
		case 'U':{Solu[i]='R';break;}
		case 'D':{Solu[i]='L';break;}
		case 'R':{Solu[i]='U';break;}
		case 'L':{Solu[i]='D';break;}
		}
		break;
	}
	case 8:{
		switch(Solu[i]){
		case 'F':{Solu[i]='R';break;}
		case 'B':{Solu[i]='L';break;}
		case 'U':{Solu[i]='F';break;}
		case 'D':{Solu[i]='B';break;}
		case 'R':{Solu[i]='U';break;}
		case 'L':{Solu[i]='D';break;}
		}
		break;
	}
	case 9:{
		switch(Solu[i]){
		case 'F':{Solu[i]='F';break;}
		case 'B':{Solu[i]='B';break;}
		case 'U':{Solu[i]='D';break;}
		case 'D':{Solu[i]='U';break;}
		case 'R':{Solu[i]='L';break;}
		case 'L':{Solu[i]='R';break;}
		}
		break;
	}
	case 10:{
		switch(Solu[i]){
		case 'F':{Solu[i]='L';break;}
		case 'B':{Solu[i]='R';break;}
		case 'U':{Solu[i]='D';break;}
		case 'D':{Solu[i]='U';break;}
		case 'R':{Solu[i]='B';break;}
		case 'L':{Solu[i]='F';break;}
		}
		break;
	}
	case 11:{
		switch(Solu[i]){
		case 'F':{Solu[i]='B';break;}
		case 'B':{Solu[i]='F';break;}
		case 'U':{Solu[i]='D';break;}
		case 'D':{Solu[i]='U';break;}
		case 'R':{Solu[i]='R';break;}
		case 'L':{Solu[i]='L';break;}
		}
		break;
	}
	case 12:{
		switch(Solu[i]){
		case 'F':{Solu[i]='R';break;}
		case 'B':{Solu[i]='L';break;}
		case 'U':{Solu[i]='D';break;}
		case 'D':{Solu[i]='U';break;}
		case 'R':{Solu[i]='F';break;}
		case 'L':{Solu[i]='B';break;}
		}
		break;
	}
	case 13:{
		switch(Solu[i]){
		case 'F':{Solu[i]='F';break;}
		case 'B':{Solu[i]='B';break;}
		case 'U':{Solu[i]='R';break;}
		case 'D':{Solu[i]='L';break;}
		case 'R':{Solu[i]='D';break;}
		case 'L':{Solu[i]='U';break;}
		}
		break;
	}
	case 14:{
		switch(Solu[i]){
		case 'F':{Solu[i]='L';break;}
		case 'B':{Solu[i]='R';break;}
		case 'U':{Solu[i]='F';break;}
		case 'D':{Solu[i]='B';break;}
		case 'R':{Solu[i]='D';break;}
		case 'L':{Solu[i]='U';break;}
		}
		break;
	}
	case 15:{
		switch(Solu[i]){
		case 'F':{Solu[i]='B';break;}
		case 'B':{Solu[i]='F';break;}
		case 'U':{Solu[i]='L';break;}
		case 'D':{Solu[i]='R';break;}
		case 'R':{Solu[i]='D';break;}
		case 'L':{Solu[i]='U';break;}
		}
		break;
	}
	case 16:{
		switch(Solu[i]){
		case 'F':{Solu[i]='R';break;}
		case 'B':{Solu[i]='L';break;}
		case 'U':{Solu[i]='B';break;}
		case 'D':{Solu[i]='F';break;}
		case 'R':{Solu[i]='D';break;}
		case 'L':{Solu[i]='U';break;}
		}
		break;
	}
	case 17:{
		switch(Solu[i]){
		case 'F':{Solu[i]='U';break;}
		case 'B':{Solu[i]='D';break;}
		case 'U':{Solu[i]='B';break;}
		case 'D':{Solu[i]='F';break;}
		case 'R':{Solu[i]='R';break;}
		case 'L':{Solu[i]='L';break;}
		}
		break;
	}
	case 18:{
		switch(Solu[i]){
		case 'F':{Solu[i]='U';break;}
		case 'B':{Solu[i]='D';break;}
		case 'U':{Solu[i]='R';break;}
		case 'D':{Solu[i]='L';break;}
		case 'R':{Solu[i]='F';break;}
		case 'L':{Solu[i]='B';break;}
		}
		break;
	}
	case 19:{
		switch(Solu[i]){
		case 'F':{Solu[i]='U';break;}
		case 'B':{Solu[i]='D';break;}
		case 'U':{Solu[i]='F';break;}
		case 'D':{Solu[i]='B';break;}
		case 'R':{Solu[i]='L';break;}
		case 'L':{Solu[i]='R';break;}
		}
		break;
	}
	case 20:{
		switch(Solu[i]){
		case 'F':{Solu[i]='U';break;}
		case 'B':{Solu[i]='D';break;}
		case 'U':{Solu[i]='L';break;}
		case 'D':{Solu[i]='R';break;}
		case 'R':{Solu[i]='B';break;}
		case 'L':{Solu[i]='F';break;}
		}
		break;
	}
	case 21:{
		switch(Solu[i]){
		case 'F':{Solu[i]='D';break;}
		case 'B':{Solu[i]='U';break;}
		case 'U':{Solu[i]='B';break;}
		case 'D':{Solu[i]='F';break;}
		case 'R':{Solu[i]='L';break;}
		case 'L':{Solu[i]='R';break;}
		}
		break;
	}
	case 22:{
		switch(Solu[i]){
		case 'F':{Solu[i]='D';break;}
		case 'B':{Solu[i]='U';break;}
		case 'U':{Solu[i]='R';break;}
		case 'D':{Solu[i]='L';break;}
		case 'R':{Solu[i]='B';break;}
		case 'L':{Solu[i]='F';break;}
		}
		break;
	}
	case 23:{
		switch(Solu[i]){
		case 'F':{Solu[i]='D';break;}
		case 'B':{Solu[i]='U';break;}
		case 'U':{Solu[i]='F';break;}
		case 'D':{Solu[i]='B';break;}
		case 'R':{Solu[i]='R';break;}
		case 'L':{Solu[i]='L';break;}
		}
		break;
	}
	case 24:{
		switch(Solu[i]){
		case 'F':{Solu[i]='D';break;}
		case 'B':{Solu[i]='U';break;}
		case 'U':{Solu[i]='L';break;}
		case 'D':{Solu[i]='R';break;}
		case 'R':{Solu[i]='F';break;}
		case 'L':{Solu[i]='B';break;}
		}
		break;
	}
	}
}

