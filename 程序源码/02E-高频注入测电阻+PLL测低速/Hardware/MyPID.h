#ifndef __MYPID_H
#define __MYPID_H

#include <stdint.h>

/*================== 通用定点PID ==================
  组织方式参考江协科技平衡车测试程序的 PID.c：
  一个结构体承载全部状态，配 Init / Reset / Compute 三个函数，
  调用方只管传参和取输出，不关心内部运算。

  区别在于本库全程定点整数，系数用Q格式传入，避免在20kHz中断里
  做浮点运算（Cortex-M3无硬件FPU，浮点会引入上千周期的开销）。

  量纲换算示例（电流环，Q12）：
      Kp_Q12 = Kp[V/A] ÷ 3.5mV × 1000 × 4096
      Ki_Q12 = Ki[s^-1] × Ts[s] ÷ 3.5mV × 1000 × 4096
  换算出的是“每mA误差对应多少个CCR”，所以Ref/Act也必须用mA。
==========================================================================*/

#define MYPID_Q_DEFAULT		12		//默认Q12：1个输出单位 = 4096

typedef struct
{
	int32_t KpQ;			//比例系数，Q格式（Q12时 = 实际值×4096）
	int32_t KiQ;			//积分系数×采样周期Ts，Q格式
	int32_t KdQ;			//微分系数÷采样周期Ts，Q格式，不用时填0
	int32_t Integ;			//积分累加器，Q格式
	int32_t Err;			//本拍误差
	int32_t LastErr;		//上拍误差，微分项用
	int32_t OutMaxQ;		//输出限幅，Q格式，内部由工程单位左移得到
	uint8_t QBits;			//小数位数
} MyPID_t;

/**
  * 函    数：PID初始化
  * 参    数：p      结构体指针
  * 参    数：KpQ    比例系数，Q格式
  * 参    数：KiQ    积分系数×Ts，Q格式
  * 参    数：KdQ    微分系数÷Ts，Q格式
  * 参    数：OutMax 输出限幅的工程单位（如PWM计数值3600），内部自动左移QBits
  * 参    数：QBits  小数位数
  * 返 回 值：无
  * 说    明：系数在外部按量纲换算好后传入，本函数不做任何浮点运算
  */
void MyPID_Init(MyPID_t *p, int32_t KpQ, int32_t KiQ, int32_t KdQ, int32_t OutMax, uint8_t QBits);

/**
  * 函    数：清积分与历史误差
  * 参    数：p 结构体指针
  * 返 回 值：无
  * 说    明：闭环使能的瞬间调用，避免上次残留的积分直接推动输出
  */
void MyPID_Reset(MyPID_t *p);

/**
  * 函    数：PID单步运算
  * 参    数：p   结构体指针
  * 参    数：Ref 目标值（与系数同量纲，电流环为mA）
  * 参    数：Act 实际值（同上）
  * 返 回 值：输出量，工程单位（电流环为PWM计数值，可正可负）
  * 说    明：积分项先限幅再与比例项相加，两者限幅到同一门限，
  *           输出饱和时积分不再继续累积，即抗积分饱和；
  *           输出为负表示反向，由调用方决定如何施加到执行机构
  */
int32_t MyPID_Compute(MyPID_t *p, int32_t Ref, int32_t Act);

#endif
