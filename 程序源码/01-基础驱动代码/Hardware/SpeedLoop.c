#include "stm32f10x.h"                  // Device header
#include "SpeedLoop.h"

/*================== 测速模块（速度环 PI 已回退） ==================
  一、本文件现在只做两件事
      1. SpeedLoop_Update：每 50ms 把编码器增量换成输出轴转速，写 SpdActL/R
      2. SpeedLoop_FilterTick：每 1ms 做时间常数 8ms 的一阶平滑，写 SpdFiltL/R
      速度环 PI、目标转速、使能开关全部移除。回退原因：编码器计数方向与驱动
      方向对不上时，PI 形成正反馈，转速被前馈压在 500rpm 的假平衡点。
      先把环路拆掉，用 MENU_CC 单独验证极性和前馈，再接速度环。
      文件名保留 SpeedLoop 只为不动 Keil 工程和 CurrentLoop 的引用。

  二、转速换算
      编码器 TI12 模式为 4 倍频，11 线 × 4 = 44 计数/圈（电机轴）
      两个 TIM 都按 16 位计数器配置，Encoder_Get 返回 50ms 增量并清零
      输出轴 rpm = 增量 / 44 / 0.05 / 9.27666 × 60 = 增量 × 2.93994
      定点系数 SL_ENC_TO_RPM_Q12 = 2.93994 × 4096 = 12042

  三、为什么还要平滑
      实测转速是 50ms 一个台阶（1 计数 = 2.94rpm，满速时一台阶可达 65rpm），
      直接拿去算反电动势前馈，每个台阶会让电压跳 156CCR（0.55V），
      电流环要为此抖一下。这里以 1ms 节拍、1/8 系数平滑，等效 τ = 8ms。

  四、SpdFilt 用 Q4 存储（1/16 rpm）
      纯整数存储时，(目标−当前)>>3 在差值小于 8 时归零，滤波器会卡在离真值
      最多 8rpm 处不动（对应 19CCR / 31mA 的前馈偏差）。Q4 把死锁门限降到
      0.5rpm，小于编码器一个计数；同时保证 SpdFilt×CL_FfQ12 在 int32 内不溢出
      （1500rpm×16×9825 = 2.36e8，int32 上限 2.15e9）。
  ========================================================================*/
#define SL_Q			12						//转速换算的定点小数位数
#define SL_FILT_SHIFT	3						//前馈用转速的平滑系数，1/8，即τ=8ms

volatile int16_t SpdActL, SpdActR;			//实测转速，输出轴rpm，50ms刷新
volatile int32_t SpdFiltL, SpdFiltR;		//平滑后的转速，Q4（1/16 rpm），给反电动势前馈

/**
  * 函    数：测速模块初始化
  * 参    数：无
  * 返 回 值：无
  * 说    明：只清变量；上电后第一拍测速就会写入真实值
  */
void SpeedLoop_Init(void)
{
	SpdActL = 0;
	SpdActR = 0;
	SpdFiltL = 0;
	SpdFiltR = 0;
}

/**
  * 函    数：转速换算节拍，每50ms一次
  * 参    数：EncL / EncR 编码器这段时间的增量（计数）
  * 返 回 值：无
  * 说    明：只更新转速，不碰 CurRef——电流指令由主循环按键给出
  */
void SpeedLoop_Update(int16_t EncL, int16_t EncR)
{
	SpdActL = (int16_t)(((int32_t)EncL * SL_ENC_TO_RPM_Q12) >> SL_Q);
	SpdActR = (int16_t)(((int32_t)EncR * SL_ENC_TO_RPM_Q12) >> SL_Q);
}

/**
  * 函    数：转速平滑，每1ms一次
  * 参    数：无
  * 返 回 值：无
  * 说    明：一阶低通，把50ms的台阶摊开，供20kHz电流环算反电动势前馈
  */
void SpeedLoop_FilterTick(void)
{
	SpdFiltL += (((int32_t)SpdActL << 4) - SpdFiltL) >> SL_FILT_SHIFT;
	SpdFiltR += (((int32_t)SpdActR << 4) - SpdFiltR) >> SL_FILT_SHIFT;
}
