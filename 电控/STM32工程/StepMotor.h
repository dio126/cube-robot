#ifndef __STEPMOTOR_H
#define __STEPMOTOR_H
#include "stm32f10x.h"
#include "delay.h"
#include "sys.h"

#define	MOTOR_CLK				RCC_APB2Periph_GPIOA

#define MOTOR_A 				GPIO_Pin_1
#define MOTOR_B 				GPIO_Pin_2
#define MOTOR_C 				GPIO_Pin_3
#define MOTOR_D 				GPIO_Pin_4
#define MOTOR_PROT 			GPIOA

#define MOTOR_A_HIGH GPIO_SetBits(MOTOR_PROT,MOTOR_A)
#define MOTOR_A_LOW GPIO_ResetBits(MOTOR_PROT,MOTOR_A)

#define MOTOR_B_HIGH GPIO_SetBits(MOTOR_PROT,MOTOR_B)
#define MOTOR_B_LOW GPIO_ResetBits(MOTOR_PROT,MOTOR_B)

#define MOTOR_C_HIGH GPIO_SetBits(MOTOR_PROT,MOTOR_C)
#define MOTOR_C_LOW GPIO_ResetBits(MOTOR_PROT,MOTOR_C)

#define MOTOR_D_HIGH GPIO_SetBits(MOTOR_PROT,MOTOR_D)
#define MOTOR_D_LOW GPIO_ResetBits(MOTOR_PROT,MOTOR_D)


void Motor_Init(void);
void Motor_Rhythm_4_1_8(uint8_t step,uint8_t dly);
void Motor_Direction(uint8_t dir,uint8_t dly);
void Motor_Direction_Angle(uint8_t dir,u16 angle,uint8_t dly);
#endif
