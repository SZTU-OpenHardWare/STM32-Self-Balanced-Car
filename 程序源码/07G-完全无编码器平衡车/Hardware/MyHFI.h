#ifndef __MYHFI_H
#define __MYHFI_H

#include <stdint.h>

/*================== 500Hz 高频方波注入 ==================
  02F 中 HFI 只作为电阻在线估计的激励源：
    - 20kHz 电流环每拍调用 MyHFI_AddToDuty()；
    - 500Hz 方波周期 = 2ms = 40 个 20kHz 采样点；
    - 幅度 ±HFI_INJ_CCR，两轮同相，按轮 HfiEn 独立开关。
  注入不改变 PI 历史，只在写 PWM 前叠加到总 CCR，限幅由电流环完成。
  真正的采样、RC 逆滤波和 RL 最小二乘放在 ResistanceEstimator。
  ========================================================*/
#define HFI_INJ_CCR		360			//±360CCR = ±1.26V，PWM_ARR=3600
#define HFI_PERIOD_N	40			//20kHz / 500Hz = 2ms

/* 上电初始化：关闭注入、相位归零 */
void MyHFI_Init(void);

/* 注入使能/关闭；使能时相位从0重新开始 */
void MyHFI_SetEnable(uint8_t En);

/* 本拍把方波叠加到两路总 CCR 上，并按轮 HfiEnL/R 开关。
   DutyL/DutyR 是 PI(+前馈) 输出，限幅仍由 CurrentLoop 在调用后完成。 */
void MyHFI_AddToDuty(uint8_t HfiEnL, uint8_t HfiEnR,
                     int32_t *DutyL, int32_t *DutyR);

#endif
