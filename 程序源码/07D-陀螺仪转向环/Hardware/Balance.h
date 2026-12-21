#ifndef __BALANCE_H
#define __BALANCE_H

#include <stdint.h>
#include "MyPID.h"
#include "Attitude.h"

/*==============================================================================
  07D-陀螺仪转向环：串级直立控制（四环）+ 偏航角速度转向环

  直立回路（由外到内，周期由慢到快）：
      速度环   50ms：SpdRef(rpm) - SpdAct(rpm) --PI--> 目标俯仰角 θref
                      θref 再经 1ms 一阶低通（τ=16ms）摊开成斜坡
      位置环   50ms：PosErr(mm) --PD--> 倾角指令，与速度环输出并联叠加后
                      再按 ±BAL_SPD_OUT_MAX 限幅，抑制斜坡滑动与平地漂移
      角度环    1ms：θref - θ --P---> 目标角速度 ωref（陀螺LSB，±BAL_RATE_MAX）
      角速度环  1ms：ωref - ω --PI--> 电流指令（mA，±BAL_CUR_MAX）
      校正级    1ms：电流指令 --滞后(3Hz,−45°)--> --超前(0.5Hz,+45°)--> 限幅
      电流环  20kHz：已有，参数不动，视为理想电流源

  转向回路（07D 的唯一功能改动）：
      转向环    1ms：YawRef - YawAct --PI--> 差动电流 ΔI（mA，±BAL_YAW_CUR_MAX）
                      YawAct 来自 Z 轴陀螺 GZ，单位 0.1°/s，右转为正
                      与直立环并联合成：CurRefL = I + ΔI，CurRefR = I - ΔI
                      不串进直立环——转向只改两轮电流的差，不改总推力

  为什么从"差速 rpm"改成"偏航角速度"：
      07C 的转向环拿 50ms 的编码器差速做反馈：分辨率 2.94rpm/计数、延迟半窗
      25ms，且轮子打滑时差速与实际转向脱节。GZ 直接测车体绕竖直轴的角速度，
      2kHz 采样、1ms 进环，分辨率 0.00875°/s，天生就是转向环要控的量。
      换成角速度后，转向环从 50ms 提到 1ms，带宽不再被编码器窗口限制。

  对象模型（04-系统建模，l=60mm、η=0.6）：
      Θ/I = -151.0/(s² - 17.62²)       不稳定极点 17.62 rad/s（2.80 Hz）
      V/Θ = (g/s)(1 - s²/11.07²)       前倾 → 前进加速度
      转向对象（本版新增）：ΔI → 左轮加力、右轮减力 → 偏航角速度为正。
      轮距/绕 Z 惯量项目里没有实测，所以 tkp/tki 只给保守初值，
      上板后按"先 P 后 I、先小后大"整定，见 README 的调参一节。

  极性约定（全线统一，动任何符号前先读这段）：
      俯仰角：控制层约定前倾为正（BalTheta = BAL_TH_SIGN×Att_Pitch16 − 机械中值）
      俯仰角速度：OLED 上的 GX 前倾增大时为正
      速度  ：向前为正
      电流  ：为正时产生让车轮向前旋转的驱动力
      差速  ：SpdActL - SpdActR（左轮转速减右轮），左快右慢为正
      偏航  ：右转为正（BAL_YAW_SIGN 把原始 GZ 翻过来）
              右摇杆向右 → YawRef 为正 → ΔI 为正 → 左轮快、右轮慢 → 车向右转
      ΔI 加在左轮、减在右轮，所以 ΔI 为正时偏航角速度为正，转向对象是正增益，
      误差按常规取 (目标 - 实测) 即可，与直立角速度环相反。

  符号链（目标俯仰角 0、车体前倾 θ>0 时）：
      θ>0     --角度环-->     ωref = Kp·(0-θ) < 0          要求往负方向转回来
      ωref<0  --角速度环-->   误差(实测-目标) > 0 --> 电流 > 0
      电流>0  --车轮前推-->   GX 变负（φ̇<0）--> θ 减小 --> 回到 0

  ★ 直立角速度环的对象是负增益：电流为正会让 GX 变小，所以它的误差定义取
    (实测 - 目标)，与其它环相反。这个翻转只在 RateLoop_Update 里做一次。

  微分先行：
      角度环的 D 项直接用陀螺，不对量化后的角度做差分。角度 1 LSB = 0.0055°，
      折算成电流是几十 mA 的假微分，而陀螺 1 LSB 只折 0.01mA 级，差三个数量级。
      用陀螺也天然满足"微分先行"：θref 怎么跳都不进 D 项。
==============================================================================*/

/*---------------- 单位约定 ----------------
  角度：与 Attitude 一致，int16，1 LSB = 360/65536 = 0.0054932°
  俯仰角速度：陀螺原始 LSB（已减零偏），1 LSB = 8.75 mdps
  偏航角速度：0.1°/s（deg10/s），1 LSB = 0.1°/s，右转为正
              1 陀螺LSB = 8.75 mdps = 0.0875 × 0.1°/s = 7/80
  转速：rpm（输出轴），1 LSB = 1 rpm
  电流：mA
  增益：结构体内部 Q12，串口/蓝牙与显示用 Q1000（物理值×1000）
  ★ 五个环的输出量纲各不相同，调参时别看错：
      速度环   Kp [角度LSB/rpm]      Ki [角度LSB/rpm 每 50ms]
      角度环   Kp [陀螺LSB/角度LSB]  （纯 P，无 Kd）
      角速度环 Kp [mA/陀螺LSB]       Ki [mA/陀螺LSB 每 1ms]
      转向环   Kp [mA/(0.1°/s)]      Ki [mA/(0.1°/s) 每 1ms]
      电流环   Kp [CCR/mA]           Ki [CCR/mA 每 50us]
  ★ 转向环的量纲换了：07C 是 mA/rpm（差速），07D 是 mA per 0.1°/s。
    同样的 tkp 数字在两版里代表的物理增益不同，不要照搬。
-------------------------------------------*/

/*---------------- 偏航（转向）角速度 ----------------
  本板 X 向右、Y 向前、Z 向上，右手系下向右转是绕 +Z 顺时针，GZ 读到负值。
  控制层希望"右转为正"，所以这里取 -1。上板核对方法：
      把车拿在手里，绕竖直轴向右转（俯视顺时针），OLED 直立页 Yaw 应为正；
      若为负，说明这块板 IMU 的 Z 轴装反或轴向定义不同，把本宏改成 +1。
  Attitude 层保持 GZ 原始符号（Att_YawRaw），只在这里翻一次。 */
#define BAL_YAW_SIGN		(-1)

/* 1 陀螺LSB → 0.1°/s 的换算：8.75mdps = 0.0875 × 0.1°/s = 7/80。
   用整数乘除并做四舍五入（负数也向远离 0 的方向舍入），
   全量程最大误差 0.5 个 0.1°/s（即 0.05°/s），见 _verify_yaw.py */
#define BAL_YAW_LSB_NUM		7
#define BAL_YAW_LSB_DEN		80

#define BAL_YAW_SPD_MAX		1200	/* 满杆目标偏航角速度 ±120.0°/s（0.1°/s 单位）。
									   右摇杆 ±100 线性映射到这里 */
#define BAL_YAW_CUR_MAX		600		/* 差动电流限幅 ±600mA。
									   取半个 CL_REF_MAX：两轮合成后再钳到
									   ±CL_REF_MAX，保证单轮不超电流上限 */

/*---------------- 极性开关 ----------------*/
#define BAL_TH_SIGN			(+1)

/*---------------- 机械中值 ----------------*/
#define BAL_MECH_CENTER		ATT_MECH_CENTER_LSB		/* 机械中值 +3.4°（角度LSB，前倾为正） */

/*---------------- 限幅 ----------------*/
#define BAL_SPD_OUT_MAX		1820		/* 速度环输出（倾角指令）限幅 ±10.0° */
#define BAL_RATE_MAX		10286		/* 目标俯仰角速度限幅 ±10286 陀螺LSB = ±90.0°/s */
#define BAL_CUR_MAX			1200		/* 直立角速度环输出（电流指令）限幅 ±1200mA */
#define BAL_FALL_LSB		7282		/* 倒地判定 40°，超过即自动停机 */

/*---------------- 位置环（并联速度环，抑制斜坡滑动与平地漂移） ----------------
  不分别累加"目标位置"与"实际位置"再做差，而是直接累加两者之差：
      PosErr_um += (SpdRef - SpdAct) × 170.17µm        （50ms 一拍）
  指令与实际同源，跟得上时差值趋近 0，误差自动回稳，不会随行驶里程无限增长。
  误差按 mm 送进 PD，输出是角度LSB，直接叠加到速度环的倾角指令上。
  与 07C 完全一致，详见 07C 的 README 与 PARAMS。 */
#define POS_UM_PER_RPM_Q10	174254	/* 输出轴 1rpm 在 50ms 内走过的位移，Q10 µm */
#define POSERR_LIMIT_UM		500000	/* 位置误差钳位 ±0.5m（1LSB=1µm） */

/*---------------- 轮速修正（俯仰摆动对编码器读数的污染补偿） ----------------
  IMU 装在轮轴正上方 r = 8.4cm，真实车速 = 编码器轮速 + ω·r。
  陀螺 1LSB 折成输出轴 rpm：Q16 定标 247。
  与 07C 完全一致，只在直立页的 50ms 分支里使用，与转向环无关。 */
#define BAL_SPD_OMEGA_R_Q16	247

/*---------------- 目标俯仰角低通 ----------------*/
#define BAL_LP_SHIFT		4			/* 1ms 一节，τ = 1ms×2^4 = 16ms */

/*---------------- 增益不在这里 ----------------
  十二个数与各自的输出限幅全部作为 MyPID_t 的参数，在 User/main.c 里用
  MyPID_Init 填；随时可用蓝牙发 [pid,名称,数值] 在线改。
  本模块不持有任何增益，只按形参用 Pid->KpQ / KiQ / KdQ / QBits / OutMaxQ。
      akp   ：角度环 P，陀螺LSB per 角度LSB              （07 定稿 786）
      rkp   ：角速度环 P，mA per 陀螺LSB                  （07 定稿 110）
      rki   ：角速度环 I，mA per 陀螺LSB 每 1ms           （07 定稿 1.2）
      rkd   ：角速度环 D，mA per 陀螺LSB 每 1ms           （07 定稿 0）
      vkp   ：速度环 P，角度LSB per rpm                   （07 定稿 9000）
      vki   ：速度环 I，角度LSB per rpm 每 50ms           （07 定稿 250）
      tkp   ：转向环 P，mA per 0.1°/s                     （07D 初值 0.200）
      tki   ：转向环 I，mA per 0.1°/s 每 1ms              （07D 初值 0.002）
      poskp ：位置环 P，角度LSB per mm                    （07 定稿 488）
      poskd ：位置环 D，角度LSB per mm(ΔE)                （07 定稿 366）
  Q1000 ÷1000 即物理值，Q12 = Q1000 × 4096 / 1000
  校正级的八个 Q12 系数不走这条路：它们是固定的网络参数，写在 Balance.c 里 */

/* 串口/蓝牙调参允许的范围（Q1000），防止手误打成天文数字导致乘法溢出 */
#define BAL_GAIN_Q1000_MAX	30000

/*---------------- 对外状态（ISR 写、主循环读） ----------------*/
extern volatile int16_t BalThetaRef;	/* 本拍目标俯仰角，角度LSB（低通+限幅后） */
extern volatile int16_t BalRateRef;		/* 本拍目标俯仰角速度，陀螺LSB（角度环输出） */
extern volatile int16_t BalTheta;		/* 本拍实测俯仰角，角度LSB */
extern volatile int16_t BalCurCmd;		/* 本拍共模电流指令，mA（角速度环输出） */
extern volatile int16_t BalYawRef;		/* 目标偏航角速度，0.1°/s（右摇杆，右转为正） */
extern volatile int16_t BalYawAct;		/* 实测偏航角速度，0.1°/s（右转为正） */
extern volatile int16_t BalYawCmd;		/* 差动电流 ΔI，mA（转向环输出，1ms 刷新） */
extern volatile uint8_t BalEn;			/* 1=直立环运行 */
extern volatile uint8_t BalFall;		/* 1=曾因倾角过大自动停机 */

/*---------------- 接口 ----------------*/
void Balance_Init(void);

/* 使能/停止。停止时把电流指令与 CCR 一起清零（短路制动）
   PidSpd 在 0->1 时清速度环积分，PidYaw 清转向环积分 */
void Balance_SetEnable(uint8_t En, MyPID_t *PidSpd, MyPID_t *PidYaw);

/*================== 每环一个 Update，输入输出全走形参 ==================*/

/* 角度环 P，1ms 一拍：返回目标俯仰角速度（陀螺LSB，±BAL_RATE_MAX） */
int16_t AngleLoop_Update(int16_t ThetaRef, int16_t ThetaAct, MyPID_t *Pid);

/* 俯仰角速度环 PID，1ms 一拍：返回共模电流 mA（已限幅 ±BAL_CUR_MAX）。
   ★ 误差取 (RateAct - RateRef)：本环对象是负增益（电流>0 → GX 变小）。 */
int16_t RateLoop_Update(int16_t RateRef, int16_t RateAct, MyPID_t *Pid);

/* 目标俯仰角低通，1ms 一拍：Q4 累加器由调用方持有，首拍传 0 */
int16_t PitchRef_Filter(int16_t RawRef, int32_t *Q4State);

/* 速度环 PI，50ms 一拍：返回目标俯仰角（角度LSB，已限幅） */
int16_t SpeedLoop_PitchUpdate(int16_t SpdRef, int16_t SpdAct, MyPID_t *Pid);

/* 位置环 PD，50ms 一拍：PosErr(mm) --> 倾角指令（角度LSB，已限幅） */
int16_t PositionLoop_Update(int32_t PosErr_mm, MyPID_t *Pid);

/* 偏航角速度换算，1ms 一拍：GyroZ 为 Att_YawRaw（陀螺LSB，已减零偏，
   右转为负），返回 0.1°/s 且右转为正。纯整数，四舍五入。
   输入范围 ±32767 LSB → 输出约 ±2867（±286.7°/s），int16 足够 */
int16_t YawRate_FromGyro(int16_t GyroZ);

/* 转向环（偏航角速度环）PI，1ms 一拍：返回差动电流 ΔI（mA，已限幅）。
   YawRef/YawAct 单位 0.1°/s，右转为正；误差取 (目标 - 实测)。
   ΔI 为正 → 左轮多加、右轮少加 → 车向右转 → 偏航角速度变大，
   对象是正增益，直接交给 MyPID_Compute，不像直立角速度环那样对调 */
int16_t YawLoop_Update(int16_t YawRef, int16_t YawAct, MyPID_t *Pid);

/* 串口/蓝牙调参：Name 取 "akp"/"akd"/"rkp"/"rki"/"rkd"
   "tkp"/"tki"/"ykp"/"yki"/"vkp"/"vki"/"poskp"/"poskd"，
   ValQ1000 为物理值×1000。改增益不清积分，便于在线对比。
   返回 1=已生效，0=名称不认识 */
uint8_t Balance_SetGain(const char *Name, int32_t ValQ1000,
                        MyPID_t *PidAng, MyPID_t *PidRate, MyPID_t *PidYaw, MyPID_t *PidSpd,
                        MyPID_t *PidPos);

#endif
