#ifndef __RESISTANCEESTIMATOR_H
#define __RESISTANCEESTIMATOR_H

#include <stdint.h>

/*================== 高频注入测得的 R 的后处理 ==================
  输入：CurrentLoop 的 2ms 原始 R 最小二乘结果（mΩ），不经过 16ms 平滑。
  处理：
      R_dc：一阶低通，跟踪铜温漂和平均接触电阻
      R_ac = LPF( raw - R_dc )
  输出：R_dc 和 R_ac，单位 Ω。R_ac 送 SpeedEstimator 的 PLL。

  截止频率的选择：
      高通 0.2Hz：低于最低待测换向频率，同时去掉 R 的慢直流分量；
      低通 150Hz：高于 100rpm 输出时的换向频率（约 92.8Hz），压噪声。
  注意：这里只做滤波，不做 RL 最小二乘；RL 估计仍在 CurrentLoop 中完成。
  ==============================================================*/

#define RE_SAMPLE_TS_S		0.002f		//原始 R 每 2ms 更新一次
#define RE_HPF_HZ			0.2f		//高通转折频率
#define RE_LPF_HZ			150.0f		//低通转折频率

typedef struct
{
	float raw_ohm;			//最近一次有效原始 R
	float r_dc_ohm;			//慢直流分量
	float r_ac_ohm;			//过滤后的电阻交流分量
	float hp_alpha;			//一阶高通对应低通的系数
	float lp_alpha;			//一阶低通系数
	uint8_t valid;			//最近一次输入是否有效
} ResistanceEstimator_t;

/*初始化：initial_dc_ohm 用冷态电阻或当前已知平均电阻*/
void ResistanceEstimator_Init(ResistanceEstimator_t *est, float initial_dc_ohm);

/*只清状态，不改变滤波系数；用于切换菜单后重新开始*/
void ResistanceEstimator_Reset(ResistanceEstimator_t *est, float initial_dc_ohm);

/*每 2ms 新 R 到来时调用一次。raw_mohm<=0 视为无效。
  返回 1=本次更新成功，0=输入无效。*/
uint8_t ResistanceEstimator_Update(ResistanceEstimator_t *est, int16_t raw_mohm);

float ResistanceEstimator_GetDc(const ResistanceEstimator_t *est);
float ResistanceEstimator_GetAc(const ResistanceEstimator_t *est);

#endif
