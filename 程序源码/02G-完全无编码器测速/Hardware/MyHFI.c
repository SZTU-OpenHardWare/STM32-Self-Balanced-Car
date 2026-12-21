#include "MyHFI.h"

static uint8_t HFIEn;			//1=注入使能
static uint8_t HFIPhase;		//0~39，500Hz方波相位

/**
  * 函    数：HFI 注入初始化
  * 参    数：无
  * 返 回 值：无
  */
void MyHFI_Init(void)
{
	HFIEn = 0;
	HFIPhase = 0;
}

/**
  * 函    数：HFI 注入使能/关闭
  * 参    数：En 1=开注入，0=关注入
  * 返 回 值：无
  * 说    明：每次使能都从相位0重新开始，保证与 2ms 电阻窗口同步。
  */
void MyHFI_SetEnable(uint8_t En)
{
	HFIPhase = 0;
	HFIEn = En ? 1 : 0;
}

/**
  * 函    数：把500Hz高频方波叠加到两路总 CCR
  * 参    数：HfiEnL/HfiEnR 该轮是否允许注入
  * 参    数：DutyL/DutyR   电流环 PI(+前馈) 输出指针
  * 返 回 值：无
  * 说    明：注入关闭时不动作；开启时每拍推进一次相位。
  */
void MyHFI_AddToDuty(uint8_t HfiEnL, uint8_t HfiEnR,
                     int32_t *DutyL, int32_t *DutyR)
{
	int32_t Inj;

	if (!HFIEn || DutyL == 0 || DutyR == 0)	{return;}

	Inj = (HFIPhase < (HFI_PERIOD_N / 2)) ? HFI_INJ_CCR : -HFI_INJ_CCR;
	if (HfiEnL)	{*DutyL += Inj;}
	if (HfiEnR)	{*DutyR += Inj;}

	HFIPhase ++;
	if (HFIPhase >= HFI_PERIOD_N)	{HFIPhase = 0;}
}
