#ifndef __MOTOR_H
#define __MOTOR_H

void Motor_Init(void);
void Motor_SetPWM(uint8_t n, int8_t PWM);
void Motor_SetDuty(uint8_t n, int16_t Duty);

/*冷态电机参数：供 SpeedEstimator/MyEMFCalculator（EMF测速）、ResistanceEstimator（R/L）
  和 CurrentLoop（电流环）使用。两轮参数分开给，左右各一组。*/
#define EMF_RA_MOHM_L		2650		/*左轮电枢电阻 2.65Ω*/
#define EMF_RA_MOHM_R		2820		/*右轮电枢电阻 2.82Ω*/
#define EMF_CE_UV_PER_RPM_L	9648		/*左轮 0.00104V/转子rpm = 0.009648V/输出轴rpm*/
#define EMF_CE_UV_PER_RPM_R	9926		/*右轮 0.00107V/转子rpm = 0.009926V/输出轴rpm*/
#define EMF_TE_US_L			820			/*左轮电磁时间常数 820us*/
#define EMF_TE_US_R			803			/*右轮电磁时间常数 803us*/
#define EMF_L_UH_L			2173		/*左轮电感 L=Te*Ra≈2.173mH*/
#define EMF_L_UH_R			2264		/*右轮电感 L=Te*Ra≈2.264mH*/
#define EMF_VBUS_MV			12600		/*母线 12.6V*/

#endif
