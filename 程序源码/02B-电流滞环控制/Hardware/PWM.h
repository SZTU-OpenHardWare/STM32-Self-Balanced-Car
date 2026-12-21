#ifndef __PWM_H
#define __PWM_H

/*PWM周期计数值（ARR+1）：72MHz/(PSC+1)/(ARR+1)*/
#define PWM_ARR		1500

void PWM_Init(void);
void PWM_SetCompare1(uint16_t Ccr);
void PWM_SetCompare2(uint16_t Ccr);

#endif
