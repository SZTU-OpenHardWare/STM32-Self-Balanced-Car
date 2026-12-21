#ifndef __PWM_H
#define __PWM_H

/*PWM周期计数值（ARR+1）：72MHz/(PSC+1)/(ARR+1) = 72M/1/3600 = 20kHz*/
/*用3600而不是100，是为了让占空比分辨率到1/3600，即3.5mV/LSB*/
/*Kp=0.2V/A时，1LSB只相当于0.0175A，电流环才不会因量化产生极限环*/
#define PWM_ARR		3600

void PWM_Init(void);
void PWM_SetCompare1(uint16_t Ccr);
void PWM_SetCompare2(uint16_t Ccr);

#endif
