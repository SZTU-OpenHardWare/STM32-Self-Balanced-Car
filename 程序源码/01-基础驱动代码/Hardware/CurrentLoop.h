#ifndef __CURRENTLOOP_H
#define __CURRENTLOOP_H

#include <stdint.h>

/*电流环采样频率 = PWM频率 = 20kHz*/
/*ADC由TIM3_TRGO(OC4REF)硬件触发，DMA传输完成中断里跑PI，软件不参与定时*/
#define CL_TS_US			50			//采样周期，50us

/*电流指令范围与按键步进，单位mA*/
/*上限取1200mA：TB6612连续电流1.2A，JGA25-370额定0.45A/堵转1.3A，ADC量程±3.3A*/
/*若换成大电流驱动板，改这里即可，PI增益与量程无关*/
#define CL_REF_MAX			1200		//指令上限
#define CL_REF_STEP			20			//每次按键的步进

/*电流指令（两轮共用，正值=正转），单位mA*/
extern volatile int16_t CurRef;
/*本拍实际电流，单位mA，取自20kHz采样点*/
extern volatile int16_t CurActL, CurActR;
/*本拍PI输出的PWM计数值，范围 -PWM_ARR~PWM_ARR*/
extern volatile int16_t CurDutyL, CurDutyR;
/*1=闭环运行（电机由电流环独占控制），0=不干预（主循环直接控制电机）*/
extern volatile uint8_t CurLoopEn;

/*================== 反电动势前馈 ==================*/
/*本拍前馈占用的PWM计数值，正比于转速，供调试界面显示*/
extern volatile int16_t CurFfL, CurFfR;
/*平滑后的实测转速，Q4格式（1/16 输出轴rpm），由速度环模块维护，前馈直接读它*/
extern volatile int32_t SpdFiltL, SpdFiltR;
/*前馈系数：CePerMotorRpm单位V/转子rpm（即Ce Test保存的CeSaved），
  GearRatio为减速比，内部换算成“每输出轴rpm对应多少CCR”。上电调用一次*/
void CurrentLoop_SetEMF(float CePerMotorRpm, float GearRatio);

/*必须在ADC_CurrentInit之后调用：需要给DMA1通道1开传输完成中断*/
void CurrentLoop_Init(void);
void CurrentLoop_SetEnable(uint8_t En);
void CurrentLoop_Reset(void);

/*================== 电磁时间常数测试（20kHz阶跃记录） ==================*/
/*每拍记一次左右轮电流，共记10ms；record含100us RC，main分析前先做100us逆滤波，再求升到63.2%的时间τ=L/R*/
/*记录由DMA1通道1的传输完成中断驱动，与电流环互斥：测试时CurLoopEn必须为0，否则互抢CCR*/
#define TC_BUF_LEN			200				//记录点数，200×50us=10ms
extern volatile int16_t TC_Buf[TC_BUF_LEN];	//左轮电流记录，单位mA，已减零点；分析时会被逆滤波原地覆盖
extern volatile int16_t TC_BufR[TC_BUF_LEN];//右轮电流记录，单位mA，已减零点；分析时会被逆滤波原地覆盖
extern volatile uint8_t TC_Done;			//1=本轮已录满，主循环可以取走分析

void TC_Start(int8_t PWM);					//下一拍施加阶跃并开始记录，PWM为占空比百分比
void TC_Stop(void);							//立刻停止记录

#endif
