#ifndef __TB6600_H
#define __TB6600_H

void TB6600_Init(void);
void LClamp(int dir,int angle,int speed,int accsp);
void RClamp(int dir,int angle,int speed,int accsp);

#endif
