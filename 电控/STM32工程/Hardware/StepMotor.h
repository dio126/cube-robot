#ifndef __STEPMOTOR_H
#define __STEPMOTOR_H

void LArm_Init(void);
void LClamp_Init(void);
void RArm_Init(void);
void RClamp_Init(void);
void StepMotor_ms(int xf);
void LArm_Move(int dir,int angle,int speed);
void LClamp_Move(int dir,int angle,int speed);
void RArm_Move(int dir,int angle,int speed);
void RClamp_Move(int dir,int angle,int speed);

#endif
