#ifndef __SERIAL_H
#define __SERIAL_H

#include <stdio.h>
#include <stdint.h>

/*串口配置：USART1（PA9/PA10），8N1，9600
  9600/10 = 960字节/s，每个字节1.0417ms。八列示波帧
  "[plot,0900,0900,0900,0900,0900,0900,0900,0900]"
  共 46 字节（某列超千时该列多1字符，最长约54）→ 线上约48ms。
  发送节拍取 60ms（约16.7Hz），见 main.c 的 SER_PERIOD_MS
  为什么用9600：这是所有串口助手、蓝牙模块、USB-TTL都默认能对上的档位，
  先保证"打开就能看见数"。代价是带宽：9600下带plot前缀的八列帧约16.7Hz，
  想提高帧率必须提波特率（115200下一帧只占约4.7ms，50Hz以上随便跑）
  若实测发现点数偏少（主界面T计数增长慢于16/s），说明偶发丢帧，
  可把main.c里的SER_PERIOD_MS再加大*/
#define SER_BAUD		9600
#define SER_TX_LEN		64			//单帧文本缓冲，最长一帧约54字节，留足余量
#define SER_RX_PKT_LEN	40			//一包的缓冲，"joystick,-100,-100,100,100"共28字符
#define JOY_DEADZONE	2			//摇杆回中死区（±5%），松手不爬行；想完全照搬参考工程就改成0

/*上位机指令保持时间，单位ms。0=不启用（默认），指令一直保持，方便做阶跃/稳态测试
  改成500之类的值就是失控保护：这么久没收到新指令，main里把两轮目标转速归零
  注意按键改速时main会调Serial_CmdRelease()，退出上位机接管，不会被这个超时打扰*/
#define SER_CMD_TIMEOUT_MS	0

/*收到的数据包（已去掉方括号），以及"有一包待处理"的标志，与BlueSerial一致
  包格式：[标签,数据1,数据2,...]  例如 [joystick,0,-100,0,0]、[key,UP,PRESS]*/
extern char Serial_RxPacket[];
extern volatile uint8_t Serial_RxFlag;

void Serial_Init(void);
void Serial_SendByte(uint8_t Byte);
void Serial_SendArray(uint8_t *Array, uint16_t Length);
void Serial_SendString(char *String);
void Serial_SendNumber(uint32_t Number, uint8_t Length);
void Serial_Printf(char *format, ...);

/*上行示波帧：编码器速度环 + 两路无感测速
  [plot,左Enc,左EMF+HF,左PLL,左Sen,右Enc,右EMF+HF,右PLL,右Sen]
  方括号包住、plot 打标签、列间逗号分隔、每列定宽4位零填充，
  行尾不带 \r\n（分帧靠结尾的 ]，这点和参考工程一致）
  八列依次是：左编码器、左EMF+HF、左PLL、左Sen、
              右编码器、右EMF+HF、右PLL、右Sen，速度单位输出轴rpm
  Sen 是两段式选中的无感转速（<200rpm 用HF+EMF，>200rpm 用EMF+PLL）
  用整数拼帧、不走printf，避免和主循环OLED_Printf抢printf内部状态
  一帧 8×4 + "[plot," + 7个逗号 + ']' = 46字节（某列超千时最多+8），
  9600下线上约48ms，所以节拍取 SER_PERIOD_MS=60（约16.7Hz）；
  想回到40Hz必须把 SER_BAUD 提到115200，并同步改蓝牙模块的波特率*/
uint8_t Serial_SendScope(int16_t EncL, int16_t HfL, int16_t PllL, int16_t SenL,
                         int16_t EncR, int16_t HfR, int16_t PllR, int16_t SenR);

/*解析摇杆包 [joystick,LH,LV,RH,RV]，只取LV（前后）映射成目标转速
  摇杆值±100线性映射到±MAX_SPEED_RPM，返回1表示收到并已写入*SpdRef
  其它标签（key/slider等）一律忽略，返回0
  注意：这是格式一，分辨率9rpm，且|LV|<JOY_DEADZONE直接归零*/
uint8_t Serial_GetJoystick(int16_t *SpdRef);

/*解析裸数字指令（格式二），"100\r\n" 直接就是 100rpm，分辨率1rpm、无死区
  行尾必须是'\r'或'\n'（串口助手勾"发送新行"即可），否则收不满一行不会提交
  返回1=收到合法指令并已写入*SpdRef，0=没有新指令或格式非法
  两种格式可以同时用：方括号包走GetJoystick，方括号外面打进来的数字走GetRpm*/
uint8_t Serial_GetRpm(int16_t *SpdRef);

/*上位机指令保持计时，1ms调一次（放在TIM1的1ms中断里）
  SER_CMD_TIMEOUT_MS=0时是空函数，不产生代码*/
void Serial_CmdTick(void);

/*查询指令是否超时，1=需要把目标转速归0。SER_CMD_TIMEOUT_MS=0时永远返回0*/
uint8_t Serial_CmdExpired(void);

/*退出上位机接管（按 K2/K3 手动改速时调用），之后超时保护不再清零*/
void Serial_CmdRelease(void);

uint8_t Serial_GetRxFlag(void);
uint8_t Serial_GetRxData(void);

#endif
