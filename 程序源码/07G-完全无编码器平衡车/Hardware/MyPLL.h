#ifndef __MYPLL_H
#define __MYPLL_H

#include <stdint.h>

/*================== 反电动势锁相环（EMF+PLL） ==================
  本模块只封装 5kHz 正交锁相环内核：
    - 输入：4 点平均后的瞬时反电动势，mV，5kHz；
    - 内部：EMF 高通/低通、NCO 正交混频、I/Q 两级低通、PI 环路；
    - 输出：f_out 换算出的输出轴转速（rpm，只取幅值）。

  20kHz 瞬时 EMF 采样、4 点平均、HF+EMF 低速测速和两段式切换仍在
  SpeedEstimator 中；每轮 SpeedEstimator 持有一个 MyPLL_t 实例。
  2ms 更新流程：
    MyPLL_SetCoarseRpm()  每 2ms 用宏 R 粗估更新截止频率和播种值；
    MyPLL_Update()        未播种时自动播种，再跑一次 PLL 环路；
    MyPLL_GetOutputRpm()  读出 PLL 有效频率对应的 rpm。
  20kHz 链路：
    MyPLL_Sample()        每个 5kHz 点做滤波、混频和 I/Q 解调。
  ==============================================================*/
#define EP_SAMPLE_HZ		5000.0f		//PLL 混频/滤波采样率
#define EP_LOOP_TS_S		0.002f		//环路更新周期（500Hz）

/* EMF 高通：动态取粗估 6 次换向谐波频率的 0.8 倍；未播种/失锁时退回固定值 */
#define EP_EMF_HPF_HZ		150.0f
#define EP_EMF_HPF_RATIO	0.8f
/* EMF 低通：截止 = 1.5 × 粗估 6 次换向谐波频率 */
#define EP_EMF_LPF_RATIO	1.5f
#define EP_PD_LP_HZ			150.0f		//I/Q 两级低通截止
#define EP_LOOP_FN_HZ		25.0f		//PLL 自然频率（提高带宽以跟踪快速加减速）
#define EP_LOOP_ZETA		0.8f		//阻尼比

/* 粗估频率一致性保护：PLL 频率偏离宏 R 粗估超过窗口并连续确认后，
   用粗估转速重新播种，防止锁到 3 次/12 次等非目标谐波。 */
#define EP_COARSE_GUARD_LO		0.75f
#define EP_COARSE_GUARD_HI		1.35f
#define EP_COARSE_GUARD_TICKS	5

/* 频率/转速范围与换向事件换算 */
#define EP_FREQ_MIN_HZ		10.0f
#define EP_FREQ_MAX_HZ		1400.0f
#define EP_EVENTS_PER_REV	6.0f		//2 电刷、3 换向片：每转子转换向事件数
#define EP_GEAR_RATIO		9.27666f
#define EP_SEED_MIN_RPM		60.0f		//只允许在这个输出轴转速以上由宏定义 R 粗估播种

/* 有效幅值：I/Q 复包络幅值，单位 mV；低于门限持续 500ms 清状态 */
#define EP_LOCK_AMP_MV		10.0f
#define EP_LOST_TIMEOUT_TICKS	250

/* 1Hz 对应的 NCO 相位增量：2^32 / 5000 */
#define EP_PHASE_PER_HZ		858993.4592f

typedef struct
{
	uint32_t phase;			//NCO 相位累加器
	uint32_t f_word;		//每个 5kHz 采样的相位增量
	float f_int;			//频率积分器，Hz
	float f_est;			//最近一次 PLL 频率，Hz
	float f_out;			//最近一次有效时的频率，Hz，用于短时保持
	float kp;				//比例，Hz/rad
	float ki;				//积分，Hz/(rad·s)
	float phase_error;		//鉴相器输出，rad

	int32_t hp_alpha;		//EMF 高通系数，Q15；随粗估 6 次谐波频率更新
	int32_t lp_alpha;		//EMF 低通系数，Q15；1.5 × 粗估 6 次谐波频率
	int32_t pd_alpha;		//I/Q 低通系数，Q12
	int32_t dc;				//反电动势直流估计，mV
	int32_t lp;				//EMF 低通状态，mV
	int32_t i1, i2;			//同相支路两级低通，mV
	int32_t q1, q2;			//正交支路两级低通，mV
	float f_coarse;			//宏定义 R 粗估的 6 次谐波频率，Hz
	float f_cutoff;			//上次计算 HPF/LPF 系数时的粗估频率，Hz；用于降低 expf 次数
	float coarse_rpm;		//宏定义 R 粗估的输出轴转速，rpm，带方向

	uint16_t low_amp_count;	//低幅值连续计数
	uint8_t bad_freq_count;	//PLL 频率偏离粗估的连续确认计数
	uint8_t seeded;			//1=PLL 已播种/正在跟踪
	uint8_t valid;			//1=当前复包络幅值足够
} MyPLL_t;

/* 初始化系数并清状态；每个轮子上电初始化一次 */
void MyPLL_Init(MyPLL_t *pll);

/* 清 PLL 相位/频率/滤波器状态，不清系数；进入/退出速度界面时调用 */
void MyPLL_Clear(MyPLL_t *pll);

/* 用宏定义 R 的 EMF 粗估转速更新 f_coarse 和 EMF 高通/低通截止 */
void MyPLL_SetCoarseRpm(MyPLL_t *pll, float rpm_out);

/* 用指定输出轴转速给 PLL 播种，1=播种成功 */
uint8_t MyPLL_SeedRpm(MyPLL_t *pll, float rpm_out);

/* 每个 5kHz 瞬时 EMF 调用：EMF 高通/低通、正交混频、I/Q 两级低通 */
void MyPLL_Sample(MyPLL_t *pll, int16_t emf_mv);

/* 每 2ms 调用：未播种时按 EP_SEED_MIN_RPM 自动播种，然后更新 PLL 环路 */
void MyPLL_Update(MyPLL_t *pll);

/* 取当前有效 PLL 频率对应的输出轴转速幅值，rpm */
float MyPLL_GetOutputRpm(const MyPLL_t *pll);

/* 取当前宏定义 R 粗估转速（带方向），rpm；失锁时可能为 0 */
float MyPLL_GetCoarseRpm(const MyPLL_t *pll);

/* 1=已播种且当前 I/Q 幅值有效（可把 PllSpd 当作可信反馈）；0=未锁定/幅值不足 */
uint8_t MyPLL_IsValid(const MyPLL_t *pll);

#endif
