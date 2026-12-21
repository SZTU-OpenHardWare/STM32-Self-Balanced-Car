#ifndef __MOTOR_H
#define __MOTOR_H

void Motor_Init(void);
void Motor_SetPWM(uint8_t n, int8_t PWM);
void Motor_SetDuty(uint8_t n, int16_t Duty);

/*反电动势测速：U = I·Ra + Ce·n  ->  n = (U - I·Ra)/Ce
  Ra、Ce 用下面两轮各自的宏，U 由该路当前 CCR 按母线电压换算。
  n=1 左轮、2 右轮；返回输出轴 rpm，同时写入 EmfSpdL/EmfSpdR。*/
/*两轮参数分开给：2026-12-15 用 01 的 Ra/Ce/Te Test 复测，左右各一组*/
#define EMF_RA_MOHM_L		2650		/*左轮电枢电阻 2.65Ω*/
#define EMF_RA_MOHM_R		2820		/*右轮电枢电阻 2.82Ω*/
#define EMF_CE_UV_PER_RPM_L	9648		/*左轮 0.00104V/转子rpm = 0.009648V/输出轴rpm*/
#define EMF_CE_UV_PER_RPM_R	9926		/*右轮 0.00107V/转子rpm = 0.009926V/输出轴rpm*/
#define EMF_TE_US_L			820			/*左轮电磁时间常数 820us*/
#define EMF_TE_US_R			803			/*右轮电磁时间常数 803us*/
#define EMF_L_UH_L			3173		/*左轮电感 L=Te*Ra≈2.173mH*/
#define EMF_L_UH_R			3264		/*右轮电感 L=Te*Ra≈2.264mH*/
#define EMF_VBUS_MV			12000		/*母线 12.0V*/

extern volatile int16_t EmfSpdL, EmfSpdR;
int16_t GetSpeed_FromEMF(int8_t n, int16_t Current_mA);

#endif
