#ifndef __BALANCE_H
#define __BALANCE_H

#include <stdint.h>
#include "MyPID.h"
#include "Attitude.h"

/*==============================================================================
  串级直立控制（四环）：速度环 PI → 角度环 P → 角速度环 PI → 电流环 PI
  另加一条并行支路：转向环 PI（差速），输出叠加到两轮电流指令的差上

  环路与周期（由外到内，周期由慢到快）：
      速度环   50ms：SpdRef(rpm) - SpdAct(rpm) --PI--> 目标俯仰角 θref
                      θref 再经 1ms 一阶低通（τ=16ms）摊开成斜坡
      位置环   50ms：PosErr(mm) --PD--> 倾角指令，与速度环输出并联叠加后
                      再按 ±BAL_SPD_OUT_MAX 限幅，抑制斜坡滑动与平地漂移
      角度环    1ms：θref - θ --P---> 目标角速度 ωref（陀螺LSB，±BAL_RATE_MAX）
                      θ 已扣机械中值 BAL_MECH_CENTER，物理直立处 θ=0
                      角度环已取消 D 项：微分作用由内层角速度环（直接吃陀螺）承担
      角速度环  1ms：ωref - ω --PI--> 电流指令（mA，±BAL_CUR_MAX）
      校正级    1ms：电流指令 --滞后(3Hz,−45°)--> --超前(0.5Hz,+45°)--> 限幅
                      两级都是直流增益 1 的一阶网络，只改相位不改静态标度
      电流环  20kHz：已有，参数不动，视为理想电流源

      转向环   50ms：TurnRef - (SpdActL - SpdActR) --PI--> 差动电流 ΔI
                      与直立环并联合成：CurRefL = I + ΔI，CurRefR = I - ΔI
                      不串进直立环——转向只改两轮电流的差，不改总推力

  对象模型（04-系统建模，l=60mm、η=0.6）：
      Θ/I = -151.0/(s² - 17.62²)       不稳定极点 17.62 rad/s（2.80 Hz）
      V/Θ = (g/s)(1 - s²/11.07²)       前倾 → 前进加速度

  极性约定（全线统一，动任何符号前先读这段）：
      俯仰角：前倾为正（Attitude 层已定，见 Attitude.h 的极性说明）
      角速度：OLED 上的 GX 前倾增大时为正
      速度  ：向前为正
      电流  ：为正时产生让车轮向前旋转的驱动力
      于是 Θ/I 那个负号表现为：电流为正 → 车轮前推 → 车体后仰 → GX 变小
      差速  ：SpdActL - SpdActR（左轮转速减右轮），左快右慢为正
      转向  ：右摇杆向右为正 → 目标差速为正 → 左轮快、右轮慢 → 车向右转
              差动电流 ΔI 加在左轮、减在右轮，所以 ΔI 为正时差速变大，转向环
              的对象是正增益，误差按常规取 (目标 - 实测) 即可，与角速度环相反

  符号链（目标俯仰角 0、车体前倾 θ>0 时）：
      θ>0     --角度环-->     ωref = Kp·(0-θ) < 0          要求往负方向转回来
      ωref<0  --角速度环-->   误差(实测-目标) > 0 --> 电流 > 0
      电流>0  --车轮前推-->   GX 变负（φ̇<0）--> θ 减小 --> 回到 0

  ★ 角速度环的对象是负增益：电流为正会让 GX 变小，所以它的误差定义取
    (实测 - 目标)，与其它三轮相反。这个翻转只在 RateLoop_Update 里做一次。

  为什么插一级角速度环：
      角度环直接出电流时，只能靠 D 项（陀螺）补相位，而陀螺增益一调大
      就连传感器噪声一起放大。插一级角速度环后，内环先把"电流→角速度"
      这一段的增益和相位压平，外环只管慢速姿态，角度环的 Kd 通常保持 0。

  微分先行：
      角度环的 D 项直接用陀螺，不对量化后的角度做差分。角度 1 LSB = 0.0055°，
      折算成电流是几十 mA 的假微分，而陀螺 1 LSB 只折 0.01mA 级，差三个数量级。
      用陀螺也天然满足"微分先行"：θref 怎么跳都不进 D 项。
==============================================================================*/

/*---------------- 单位约定 ----------------
  角度：与 Attitude 一致，int16，1 LSB = 360/65536 = 0.0054932°
  角速度：陀螺原始 LSB（已减零偏），1 LSB = 8.75 mdps
  转速：rpm（输出轴），1 LSB = 1 rpm
  电流：mA
  增益：结构体内部 Q12，串口/蓝牙与显示用 Q1000（物理值×1000）
  ★ 五个环的输出量纲各不相同，调参时别看错：
      速度环   Kp [角度LSB/rpm]      Ki [角度LSB/rpm 每 50ms]
      角度环   Kp [陀螺LSB/角度LSB]  （纯 P，无 Kd）
      角速度环 Kp [mA/陀螺LSB]       Ki [mA/陀螺LSB 每 1ms]
      转向环   Kp [mA/rpm]           Ki [mA/rpm 每 50ms]
      电流环   Kp [CCR/mA]           Ki [CCR/mA 每 50us]
-------------------------------------------*/

/*---------------- 极性开关 ----------------
  姿态层已把"前倾为正"定死（ATT_ACC_FWD_SIGN = ATT_GYRO_SIGN = +1），
  所以这里保持 (+1)：BalTheta 就是前倾为正的实测角，可以直接和 θref 比。
  留着这个宏是给换 IMU 或回退旧极性用的——实测角与陀螺必须同乘一个符号，
  翻一个不翻另一个，会让角度环的 P 和角速度环的输入打架。 */
#define BAL_TH_SIGN			(+1)

/*---------------- 机械中值 ----------------
  车体物理直立时，融合角并不读 0——IMU 贴装倾角、电池与电机的重心偏差都会
  留下一个固定偏置。控制里把"实测角 − 机械中值"当误差，于是物理直立处误差
  才是 0，车不会为了把读数拉回 0 而持续前倾或后仰。
  数值定义在 Attitude.h 的 ATT_MECH_CENTER_LSB（那是传感器安装倾角，Attitude.c
  要用它算加速度投影和陀螺增益），本文件只引用，不再写第二份。
  3.4° × 182.044 LSB/° = 618.95 → 619，反算 619×0.0054932 = 3.4003°。
  读数偏向反方向时把 Attitude.h 里那个宏改成 -619 即可。 */
#define BAL_MECH_CENTER		ATT_MECH_CENTER_LSB		/* 机械中值 +3.4°（角度LSB，前倾为正） */

/*---------------- 限幅 ----------------
  电流限幅作为 PID 的 OutMax 随增益一起在 User/main.c 里填，本模块只为
  目标角速度单独留一个常量——它没有对应的 MyPID 字段，只在这里限 */
#define BAL_SPD_OUT_MAX		1820		/* 速度环输出（倾角指令）限幅 ±10.0°（1820×0.0054932=9.998°） */
#define BAL_RATE_MAX		10286		/* 目标角速度限幅 ±10286 陀螺LSB = ±90.0°/s
									   （陀螺 1 LSB = 8.75mdps = 0.00875°/s；
									    90 ÷ 0.00875 = 10285.7 → 10286） */
#define BAL_CUR_MAX			1200		/* 角速度环输出（电流指令）限幅 ±1200mA */
#define BAL_FALL_LSB		7282		/* 倒地判定 40°，超过即自动停机 */

/*---------------- 转向环 ----------------
  参考工程（00-平衡车测试程序）的做法：TurnPID.Target = RH/100×SpeedLevel，
  Actual = 左轮转速 - 右轮转速，输出直接当"差分PWM"加到两轮上。
  本项目把差分PWM换成差分电流：输出 ΔI 后 CurRefL = I+ΔI、CurRefR = I-ΔI，
  仍由 20kHz 电流环跟踪，所以转向的带宽和精度都跟着电流环走。 */
#define BAL_TURN_SPD_MAX	150			/* 满杆差速目标 ±150rpm（左-右，
									   即两轮各偏 ±75rpm），摇杆±100 线性映射 */
#define BAL_TURN_CUR_MAX	600			/* 差动电流限幅 ±600mA。
									   取半个 CL_REF_MAX：两轮合成后再钳到
									   ±CL_REF_MAX，保证单轮不超电流上限 */

/*---------------- 位置环（并联速度环，抑制斜坡滑动与平地漂移） ----------------
  不分别累加"目标位置"与"实际位置"再做差，而是直接累加两者之差：
      PosErr_um += (SpdRef - SpdAct) × 170.17µm        （50ms 一拍）
  指令与实际同源，跟得上时差值趋近 0，误差自动回稳，不会随行驶里程无限增长。
  误差按 mm 送进 PD，输出是角度LSB，直接叠加到速度环的倾角指令上。

  增益与老项目（60mm 轮径）逐点一致：老项目 PosPID 的 Kp=200、Kd=150，输出
  单位是 0.01 角度LSB，最后统一 /100 折成角度LSB，于是等效 2 角度LSB/mm 与
  1.5 角度LSB/mm(ΔE)。本车位置误差同样以 mm 为单位、输出同样是角度LSB，
  所以这两个数原样可用——轮径只进下面 POS_UM_PER_RPM 那一步（rpm→µm），
  不影响"每 mm 误差给多少角度"的刻度。
  老项目的变速增益 100-|E_mm|/6000 在 ±0.5m 限幅内恒等于 100（整除为 0），
  实际不起作用，故这里按线性 PD 实现。 */
#define POS_UM_PER_RPM_Q10	174254	/* 输出轴 1rpm 在 50ms 内走过的位移，Q10 µm：
									   π×65mm/60×0.05s×1000 = 170.17µm，×1024 = 174254 */
#define POSERR_LIMIT_UM		500000	/* 位置误差钳位 ±0.5m（1LSB=1µm），
									   防堵转、打滑等异常下误差无界增长 */

/*---------------- 轮速修正（俯仰摆动对编码器读数的污染补偿） ----------------
   IMU 装在轮轴正上方 r = 8.4cm。车体绕轮轴俯仰时，IMU 除随车平动外还有
   切向速度 ω·r，真实车速 = 编码器轮速 + ω·r。
   把陀螺读数（1LSB = 0.00875°/s）直接折成输出轴 rpm：
      (0.00875×π/180) × 0.084 × 60 / (π×0.065) = 0.003769 rpm/LSB
   Q16 定标：0.003769×65536 = 247.0 → 247（残差 < 0.02%）
   前倾为正（与本车 BAL_TH_SIGN 极性一致），故 ω>0 时修正量为正、直接相加。
   量级：8.75°/s → 3.8rpm，87.5°/s → 38rpm */
#define BAL_SPD_OMEGA_R_Q16	247		/* 陀螺 1LSB 折成输出轴 rpm，Q16 */

/*---------------- 目标俯仰角低通 ----------------
  速度环 50ms 才更新一次，若直接送给 1ms 的角度环，倾角指令就是 50ms 一跳的台阶。
  1ms 里做一阶低通，τ = 1ms×2^SHIFT = 16ms（约 10Hz），与整定时的 16ms 对应。
  用 Q4 定点累加，避免整数右移在差值小于 16 时被截断成 0（会留下死区） */
#define BAL_LP_SHIFT		4

/*---------------- 增益不在这里 ----------------
  十二个数与各自的输出限幅全部作为 MyPID_t 的参数，在 User/main.c 里用
  MyPID_Init 填；随时可用蓝牙发 [pid,名称,数值] 在线改。
  本模块不持有任何增益，只按形参用 Pid->KpQ / KiQ / KdQ / QBits / OutMaxQ。
      akp   ：角度环 P，陀螺LSB per 角度LSB              （07 定稿 786）
      rkp   ：角速度环 P，mA per 陀螺LSB                  （07 定稿 110）
      rki   ：角速度环 I，mA per 陀螺LSB 每 1ms           （07 定稿 1.2）
      rkd   ：角速度环 D，mA per 陀螺LSB 每 1ms           （07 定稿 0，留作临时加阻尼）
      vkp   ：速度环 P，角度LSB per rpm                   （07 定稿 9000）
      vki   ：速度环 I，角度LSB per rpm 每 50ms           （07 定稿 250）
      tkp   ：转向环 P，mA per rpm（差速误差）            （07 定稿 610）
      tki   ：转向环 I，mA per rpm 每 50ms                （07 定稿 488）
      poskp ：位置环 P，角度LSB per mm                    （07 定稿 488）
      poskd ：位置环 D，角度LSB per mm(ΔE)                （07 定稿 366）
  Q1000 ÷1000 即物理值，Q12 = Q1000 × 4096 / 1000
  校正级的八个 Q12 系数不走这条路：它们是固定的网络参数，写在 Balance.c 里 */

/* 串口/蓝牙调参允许的范围（Q1000），防止手误打成天文数字导致乘法溢出。
   上限受 Serial_ParseInt 的 30000 钳位限制，再大也收不进来 */
#define BAL_GAIN_Q1000_MAX	30000

/*---------------- 对外状态（ISR 写、主循环读） ----------------*/
extern volatile int16_t BalThetaRef;	/* 本拍目标俯仰角，角度LSB（低通+限幅后） */
extern volatile int16_t BalRateRef;		/* 本拍目标角速度，陀螺LSB（角度环输出） */
extern volatile int16_t BalTheta;		/* 本拍实测俯仰角，角度LSB（前倾为正，已扣机械中值） */
extern volatile int16_t BalCurCmd;		/* 本拍电流指令，mA（角速度环输出） */
extern volatile int16_t BalTurnRef;		/* 目标差速，rpm（右摇杆，左-右） */
extern volatile int16_t BalTurnCmd;		/* 差动电流，mA（转向环输出，50ms刷新） */
extern volatile uint8_t BalEn;			/* 1=直立环运行 */
extern volatile uint8_t BalFall;		/* 1=曾因倾角过大自动停机 */

/*---------------- 接口 ----------------*/
void Balance_Init(void);

/* 使能/停止。停止时把电流指令与 CCR 一起清零（短路制动）
   PidSpd 用来在 0->1 的瞬间清速度环积分，PidTurn 清转向环积分，
   传调用方持有的实例 */
void Balance_SetEnable(uint8_t En, MyPID_t *PidSpd, MyPID_t *PidTurn);

/*================== 每环一个 Update，输入输出全走形参 ==================*/

/* 角度环 PD，1ms 一拍： ωref = Kp·(ThetaRef-ThetaAct) - Kd·(θ-θ_last)
   返回目标角速度（陀螺LSB），已限幅 ±BAL_RATE_MAX。
   D 项对实测角差分、符号取负，与 P 项同向抑制；内层角速度环本身已是
   高带宽微分环节，两级微分串联后相位容易被推过头，Kd 必须从小给。
   Pid 只借 KpQ/KdQ/QBits/LastAct/FirstRun，不能改调 MyPID_Compute。
   P 项偏大时 err 最大约 ±8700 角度LSB（±40° 倒地判定内），
   乘 KpQ 上限 122880 约 1.1e9，int32 不溢出 
   */
int16_t AngleLoop_Update(int16_t ThetaRef, int16_t ThetaAct, MyPID_t *Pid);
/* 角速度环 PID，1ms 一拍：返回电流指令 mA（已限幅 ±BAL_CUR_MAX）。
   ★ 误差取 (RateAct - RateRef)：本环对象是负增益（电流>0 → GX 变小），
     只有反着取误差才构成负反馈。内部把 Ref/Act 对调交给 MyPID_Compute，
     积分、限幅、抗饱和全部复用；对调后它的 D 项是对"目标"微分，故调用前
     临时置 KdQ=0 屏蔽，再由本函数对 RateAct 求一拍差分，符号取正 */
int16_t RateLoop_Update(int16_t RateRef, int16_t RateAct, MyPID_t *Pid);

/* 目标俯仰角低通，1ms 一拍：把 50ms 一跳的台阶摊成 τ=16ms 的斜坡。
   Q4 累加器由调用方持有，首拍传 0 即可 */
int16_t PitchRef_Filter(int16_t RawRef, int32_t *Q4State);

/* 速度环 PI，50ms 一拍：返回目标俯仰角（角度LSB，前倾为正，已限幅）。
   Pid 状态由调用方持有；使能与否则由调用方判断 */
int16_t SpeedLoop_PitchUpdate(int16_t SpdRef, int16_t SpdAct, MyPID_t *Pid);

/* 位置环 PD，50ms 一拍：PosErr(mm) --> 倾角指令（角度LSB，已限幅）。
   P 用 KpQ、D 用 KdQ，D 对误差本身差分（与老项目把 -E 塞进 Actual 通道等价）；
   只借 KpQ/KdQ/QBits/OutMaxQ/LastAct/FirstRun，不能改调 MyPID_Compute */
int16_t PositionLoop_Update(int32_t PosErr_mm, MyPID_t *Pid);

/* 转向环 PI，50ms 一拍：返回差动电流 ΔI（mA，已按 Pid->OutMaxQ 限幅）。
   DifRef 目标差速 rpm（右摇杆，左-右），DifAct 实测差速 = SpdActL - SpdActR。
   误差取 (目标 - 实测)：ΔI 为正时左轮多加、右轮少加，差速随之变大，
   对象是正增益，与角速度环相反，所以直接交给 MyPID_Compute 即可 */
int16_t TurnLoop_Update(int16_t DifRef, int16_t DifAct, MyPID_t *Pid);
/* 串口/蓝牙调参：Name 取 "akp"/"akd"/"rkp"/"rki"/"rkd"
   "tkp"/"tki"/"vkp"/"vki"/"poskp"/"poskd"，ValQ1000 为物理值×1000。
   改增益不清积分，便于在线对比。返回 1=已生效，0=名称不认识 */
uint8_t Balance_SetGain(const char *Name, int32_t ValQ1000,
                        MyPID_t *PidAng, MyPID_t *PidRate, MyPID_t *PidTurn, MyPID_t *PidSpd,
                        MyPID_t *PidPos);

#endif
