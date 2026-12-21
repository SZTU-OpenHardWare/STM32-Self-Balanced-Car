#ifndef __MYMATH_H
#define __MYMATH_H

#include <stdint.h>

/* 整数 atan2（CORDIC 算法，纯整数运算，无 FPU 依赖）
 * 输入：y、x 为直角坐标分量（int16，可含符号）
 * 输出：角度，-32768 ↔ -180°，32767 ↔ +180°（1 LSB = 360/65536 度）
 * 适用范围：全象限；定点精度约 ±0.02° */
int16_t MyAtan2(int16_t y, int16_t x);
int32_t MyClamp(int32_t original,int32_t limit);
int32_t MyDeadZoneComp(int32_t original,int32_t offset);
int32_t MyOutputOffset(int32_t original,int32_t offset);
int32_t MyRatio(int32_t a,int32_t b);
/* 整数平方根（归一化到16倍）：y = sqrt(x) * 16
 * 输入：x ∈ [0, 65536]（越界自动限幅）
 * 输出：y ∈ [0, 4096]（0→0，65536→4096），逐位算法，纯整数无乘法
 * 精度：向下取整，最大偏差 < 1 LSB（< 0.025% 满量程） */
int32_t MySqrt(int32_t x);
#endif
