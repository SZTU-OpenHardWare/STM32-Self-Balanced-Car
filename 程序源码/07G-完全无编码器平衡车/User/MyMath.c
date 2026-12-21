#include "MyMath.h"

/* CORDIC 角度表：第 i 项 = atan(2^-i)，单位 = 输出单位（65536 = 360°）
 * 由 atan(2^-i) * 65536 / 360 四舍五入得到 */
static const int16_t MyAtan2_Table[15] = {
	8192, 4836, 2555, 1297, 651, 326, 163, 82, 41, 20, 10, 5, 3, 1, 1
};

/**
  * @brief  整数 atan2（CORDIC 向量模式）
  * @param  y  直角坐标 Y 分量（int16）
  * @param  x  直角坐标 X 分量（int16）
  * @retval 角度：-32768 ↔ -180°，32767 ↔ +180°（1 LSB = 360/65536 度）
  * @note   纯整数运算，无 FPU 依赖；迭代 15 次，全象限误差 < 0.03°
  * @note   输入先归一化（同时左移放大），避免小向量时的量化死区；
  *         x<0 时先旋转 180° 折叠到一/四象限，最后补回 180°
  */
int16_t MyAtan2(int16_t y, int16_t x)
{
	int32_t xx = x;				//32位中间量，避免迭代溢出
	int32_t yy = y;
	int32_t z = 0;				//角度累加（输出单位）
	int32_t m, shift, i;

	if (x == 0 && y == 0)		//原点无定义，返回0
	{
		return 0;
	}
	if (x == 0)					//90°边界：atan2(±y,0)=±90°
	{
		return (y >= 0) ? 16384 : -16384;
	}

	if (xx < 0)					//折叠到一/四象限，最后补回180°
	{
		xx = -xx;
		yy = -yy;
	}

	/* 输入归一化：把(xx,yy)同时左移，使大者接近满量程，
	 * 消除小向量在迭代后期的量化死区（CORDIC角度与缩放无关） */
	m = (yy < 0) ? -yy : yy;
	if (xx > m) m = xx;
	shift = 0;
	while (m < 16384 && shift < 15)
	{
		m <<= 1;
		shift ++;
	}
	xx <<= shift;
	yy <<= shift;

	for (i = 0; i < 15; i++)	//CORDIC向量模式：旋转(xx,yy)向x轴靠拢，z累加旋转角
	{
		/* 向零取整移位：负数的算术右移(>>)向下取整，-1>>i恒为-1会破坏收敛 */
		int32_t dx = (xx >= 0) ? (xx >> i) : -((-xx) >> i);
		int32_t dy = (yy >= 0) ? (yy >> i) : -((-yy) >> i);
		if (yy >= 0)			//顺时针旋转：角度减小
		{
			xx = xx + dy;
			yy = yy - dx;
			z += MyAtan2_Table[i];
		}
		else					//逆时针旋转：角度增大
		{
			xx = xx - dy;
			yy = yy + dx;
			z -= MyAtan2_Table[i];
		}
	}

	if (x < 0)					//补回180°（=32768单位），并回卷到[-32768,32767]
	{
		z += 32768;
		if (z > 32767) z -= 65536;
	}

	return (int16_t)z;
}

int32_t MyClamp(int32_t original,int32_t limit)
{
	if(original>=limit)	
	{
		return limit;
	}
    if(original<=-limit)
	{
		return -limit;
	}
	return original;
}

//死区补偿
int32_t MyDeadZoneComp(int32_t original,int32_t offset)
{
    if(0<=original && original<=offset)	
	{
		return offset;
	}
    if(0>=original && original>=-offset)
	{
		return -offset;
	}
	return original;
}

//输出偏移
int32_t MyOutputOffset(int32_t original,int32_t offset)
{
    if(0<=original)	
	{
		return original+offset;
	}
    if(0>=original)
	{
		return original-offset;
	}
	return original;
}

int32_t MyRatio(int32_t a,int32_t b){
	if (b==0){
		return 1;
	}else{
		return a/b;
	}
}

/**
  * @brief  整数平方根（归一化到16倍）：y = sqrt(x) * 16
  * @param  x  输入，∈ [0, 65536]（越界自动限幅）
  * @retval y ∈ [0, 4096]（0→0，65536→4096）
  * @note   逐位（bit-by-bit）算法：从最高位开始试位，纯移位+加法，无乘法除法
  * @note   内部计算 isqrt(x<<8) = isqrt(x*256) = sqrt(x)*16，避免浮点
  * @note   向下取整，最大偏差 < 1 LSB（< 0.025% 满量程，Python 全范围验证）
  */
int32_t MySqrt(int32_t x)
{
	uint32_t n, res, bit;

	if (x <= 0)					//输入保护：负数/0 返回 0
	{
		return 0;
	}
	if (x > 65536)				//输入保护：上限限幅
	{
		x = 65536;
	}

	n = (uint32_t)x << 8;		//sqrt(x)*16 = isqrt(x*256)，x<<8 后最大 2^24
	res = 0;
	bit = 0x40000000;			//从 2^30 开始试位（> 2^24，首轮定位用）
	while (bit > n)				//找到不超过 n 的最高试探位
	{
		bit >>= 2;
	}
	while (bit != 0)			//逐位构造平方根
	{
		if (n >= res + bit)		//当前位可取：res 2bit增长
		{
			n -= res + bit;
			res = (res >> 1) + bit;
		}
		else					//当前位不可取
		{
			res >>= 1;
		}
		bit >>= 2;
	}
	return (int32_t)res;
}
