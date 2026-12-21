#ifndef __SPEEDESTIMATOR_H
#define __SPEEDESTIMATOR_H

#include <stdint.h>

/*================== 电阻交流分量 PLL 测速 ==================
  输入：ResistanceEstimator 输出的 R_ac（Ω），每 2ms 更新一次。
  鉴相：正交下变频 + 两级一阶低通 + atan2，输出相对 NCO 的相位误差。
  环路：二型 PLL，NCO 频率为换向纹波频率。
  输出：换向频率对应的输出轴转速（rpm，只给显示/串口，不进入速度闭环）。

  换向事件数：
      2 电刷 + 3 换向片 = LCM(2,3) = 6 次/转子转。
      如果实测电阻纹波确实只有 3 个主周期，修改 SE_EVENTS_PER_REV。

  自动捕获：
      SE_AUTO_SEED=1 时，先用 R_ac 的过零周期做粗捕获，等连续性满足后
      把 PLL 频率置到粗测值，再由 PLL 细跟踪。这样不依赖“上电时 PLL
      已经知道转速”。SE_AUTO_SEED=0 时用 SE_INIT_FREQ_HZ 固定初值。

  输出换算：
      n_out = f_pll * 60 / (SE_EVENTS_PER_REV * SE_GEAR_RATIO)
      当前只测速度幅值；单路电阻标量不能保证分辨旋转方向。

  输出保持：
      GetOutputRpm 使用最近一次“幅值足够”时的频率 f_out，而不是瞬时 f_est。
      单拍幅值不足、或某个 2ms 原始 R 窗口无效，都不会立刻把显示清零，
      只有连续 SE_LOST_TIMEOUT_TICKS 拍（500ms）都拿不到有效幅值才清状态。
      这样低速时 R_ac 包络的短时起伏不会造成 PLL 转速间歇性归零。
  ==============================================================*/

#define SE_TS_S					0.002f		//R_ac / PLL 更新周期

/* PLL 环路参数：低带宽，适合低速稳定观测 */
#define SE_PD_LP_HZ				5.0f		//鉴相器两级低通截止
#define SE_LOOP_FN_HZ			1.0f		//环路自然频率
#define SE_LOOP_ZETA			0.8f		//阻尼比

/* 速度换算 */
#define SE_EVENTS_PER_REV		6.0f		//每转子转换向事件数
#define SE_GEAR_RATIO			9.27666f	//减速比，输出轴/转子

/* 自动频率捕获 */
#define SE_AUTO_SEED			1
#define SE_INIT_FREQ_HZ			24.0f		//关闭自动捕获时的固定初值
#define SE_SEED_HYST_OHM		0.15f		//过零迟滞
#define SE_SEED_MIN_PEAK_OHM	0.20f		//粗捕获要求的最小峰值
#define SE_SEED_PERIOD_MIN		4.0f		//最短周期，单位 2ms tick（约125Hz）
#define SE_SEED_PERIOD_MAX		2000.0f		//最长周期，单位 2ms tick（约0.25Hz）
#define SE_SEED_PERIOD_TOL		0.20f		//连续周期允许偏差
#define SE_PEAK_TAU_S			1.0f		//峰值检测衰减时间

/* 有效/失锁判定：PLL 复包络幅值 */
#define SE_LOCK_AMP_OHM			0.08f		//最小复包络幅值
#define SE_LOST_TIMEOUT_TICKS	250			//连续低幅值 500ms 就复位

/* 频率限幅，避免错误种子把 NCO 拉飞 */
#define SE_FREQ_MIN_HZ			0.20f
#define SE_FREQ_MAX_HZ			120.0f

typedef struct
{
	float theta;			//NCO 相位，rad，已卷绕到 [0,2π)
	float f_int;			//频率积分器，Hz
	float f_est;			//最近一次 PLL 频率，Hz
	float f_out;			//最近一次幅值有效时的频率，Hz，用于短时丢锁保持
	float phase_error;		//鉴相器输出，rad

	float z1_re, z1_im;		//鉴相器第一级低通
	float z2_re, z2_im;		//鉴相器第二级低通

	float pd_alpha;			//鉴相器低通系数
	float kp;				//比例，Hz/rad
	float ki;				//积分，Hz/(rad·s)
	float peak_alpha;		//峰值检测衰减系数

	float peak_abs;			//R_ac 绝对值峰值包络
	float prev_ac;			//上一拍 R_ac，用于过零
	float last_cross_frac;	//上一过零点的采样内插小数
	float period_hist[3];	//粗捕获的最近三个周期，单位 tick

	uint32_t tick;			//以 2ms 为单位的采样序号
	uint32_t last_cross_tick;	//上一过零点的整数 tick
	uint16_t low_amp_count;	//低幅值连续计数
	uint16_t miss_count;	//原始 R 连续无效（未调用 Update）的计数
	uint8_t period_count;	//有效周期个数，0~3
	uint8_t have_last_cross;	//是否已有上一次过零
	uint8_t armed;			//是否已经出现过负半周
	uint8_t seeded;			//1=PLL 已播种/正在跟踪
	uint8_t valid;			//1=当前复包络幅值足够
} SpeedEstimator_t;

void SpeedEstimator_Init(SpeedEstimator_t *est);
void SpeedEstimator_Reset(SpeedEstimator_t *est);

/*每 2ms 有新 R_ac 时调用一次*/
void SpeedEstimator_Update(SpeedEstimator_t *est, float r_ac_ohm);

/*某个 2ms 原始 R 窗口无效、本轮没有新 R_ac 时调用。
  不清空有效状态，只让 NCO 按当前积分频率继续走，并累计丢样计数；
  连续丢失满 SE_LOST_TIMEOUT_TICKS 拍才复位。*/
void SpeedEstimator_Skip(SpeedEstimator_t *est);

/*用一个外部粗略转速直接给 PLL 播种（输出轴 rpm，只取幅值）。
  用于 R_ac 三次谐波/噪声导致过零粗捕获长时间失败时，用已有的
  EMF+HF 转速给 NCO 一个初值；之后 PLL 仍然只跟踪 R_ac 的相位。
  返回 1=播种成功，0=转速<=0 或超出 PLL 频率范围。*/
uint8_t SpeedEstimator_SeedRpm(SpeedEstimator_t *est, float rpm_out);

/*1=PLL 已播种（可能正处于暂时低幅值 valid=0 的保持阶段）*/
uint8_t SpeedEstimator_IsSeeded(const SpeedEstimator_t *est);

/*当前是否检测到足够幅值的换向纹波*/
uint8_t SpeedEstimator_IsValid(const SpeedEstimator_t *est);

/*PLL 观测到的换向纹波频率，Hz*/
float SpeedEstimator_GetFrequencyHz(const SpeedEstimator_t *est);

/*换算为输出轴转速，rpm；未播种/持续丢锁时返回 0，短时无效时返回 f_out 保持值*/
float SpeedEstimator_GetOutputRpm(const SpeedEstimator_t *est);

#endif
