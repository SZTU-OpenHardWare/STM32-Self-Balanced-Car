#ifndef __SERIAL_H
#define __SERIAL_H

#include <stdio.h>
#include <stdint.h>

/*串口配置：USART1（PA9/PA10），8N1，9600
  9600/10 = 960字节/s，每个字节1.0417ms。一帧"[plot,0100,0098,0120]"21字节；电流|I|>=1000时该列变5字符、整帧22字节
  → 线上21.88~22.92ms。发送节拍25ms（40Hz），占用88%~92%，余量2.1~3.1ms
  为什么用9600：这是所有串口助手、蓝牙模块、USB-TTL都默认能对上的档位，
  先保证"打开就能看见数"。代价是带宽：9600下带plot前缀的定宽帧只能跑到40Hz，
  再往上必须提波特率（115200下一帧只占1.8ms，50Hz随便跑）
  若实测发现点数比40Hz少（主界面T计数每秒涨不到40），说明偶发丢帧，
  把main.c里的SER_PERIOD_MS改成30（33Hz）就稳了*/
#define SER_BAUD		9600
#define SER_TX_LEN		64			//单帧文本缓冲，最长一帧约19字节，留足余量
#define SER_RX_PKT_LEN	40			//一包的缓冲，"joystick,-100,-100,100,100"共28字符
#define JOY_DEADZONE	5			//摇杆回中死区（±5%），松手不爬行；想完全照搬参考工程就改成0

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

/*上行示波帧：帧格式照"1-平衡车程序框架"那句
  BlueSerial_Printf("[plot,%f,%f,%f]", ...) 的约定，改写成
  [plot,目标转速,实际转速,电流指令]，形如 [plot,0100,0098,0120]
  方括号包住、plot 打标签、列间逗号分隔、每列定宽4位零填充，
  行尾不带 \r\n（分帧靠结尾的 ]，这点和参考工程一致）
  三列依次是：目标转速(rpm)、实际转速(rpm)、电流指令(mA)，均为int16定点数
  用整数拼帧、不走printf，40Hz下不会和主循环OLED_Printf抢printf内部状态
  一帧21字节，9600下线上21.88ms，所以节拍只能到40Hz（25ms，占87.5%）
  由TXE中断逐字节发送（不用DMA，DMA1整块留给ADC电流采样），
  上一帧没发完就丢本帧，不阻塞中断
  返回1=本帧已启动发送，0=上一帧还没发完、本帧被丢弃*/
uint8_t Serial_SendScope(int16_t Target, int16_t Speed, int16_t Current);

/*解析摇杆包 [joystick,LH,LV,RH,RV]
  左摇杆 LV（前后）映射成目标转速 ±MAX_SPEED_RPM；
  右摇杆 RH（左右）映射成目标偏航角速度 ±BAL_YAW_SPD_MAX（0.1°/s，右转为正），
  供 1ms 陀螺转向环用。
  返回1表示收到并已写入 *SpdRef / *YawRef（YawRef 传 0 表示不要转向量）。
  其它标签（key/slider等）一律忽略，返回0。
  注意：这是格式一，LV 分辨率9rpm，且|LV|<JOY_DEADZONE直接归零；
        RV 不参与控制（留作扩展），缺段时 YawRef 当回中处理*/
uint8_t Serial_GetJoystick(int16_t *SpdRef, int16_t *YawRef);

/*解析在线调参包 [pid,名称,数值]，例如 [pid,akp,1213]
  名称取 "akp" / "rkp" / "vkp" / "vki"，数值是物理值×1000（Q1000）
  返回1=收到并已写出名称与数值，0=没有调参包或格式非法
  调用顺序：必须先于 Serial_GetJoystick，否则摇杆包会被它吃掉；
  本函数遇到非 pid 标签时"不消费"数据包，可以安全地排在前面*/
uint8_t Serial_GetPidCmd(char *Name, uint8_t NameLen, int32_t *Val);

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
