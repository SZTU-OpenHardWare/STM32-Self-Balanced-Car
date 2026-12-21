# DIRECTORY_MAP — 03-俯仰角的解算

> 渐进式结构发现：不确定的标注 `[UNKNOWN]`，不猜测。
> 新增条目可直接写入；**删除条目、修改职责定义属结构性改动，须给 diff 并确认**。

- 更新时间：2026-12-08

## 已确认目录

| 目录 | 职责 | 允许依赖 |
|---|---|---|
| `Hardware/` | 外设驱动与算法模块：`Attitude.c/.h`（俯仰角解算）、`LSM6DS3`（SPI IMU）、`MySPI`、`ADC`、`CurrentLoop`、`SpeedLoop`、`MyPID`、`Motor`、`PWM`、`Encoder`、`OLED`、`Key`、`LED`、`Serial` | 可依赖 `Start/`、`System/`、`User/MyMath.h` |
| `User/` | 应用层：`main.c`（菜单状态机 + 1kHz 中断）、`MyMath.c/.h`（整数 CORDIC atan2 等数学库）、`stm32f10x_it.c`、`stm32f10x_conf.h` | 可依赖 `Hardware/`、`System/` |
| `System/` | 基础服务：`Delay`（us/ms 延时）、`Timer`（TIM1 1kHz 时基） | 仅依赖 `Start/` |
| `Start/` | 启动与内核：`startup_stm32f10x_md.s`、`system_stm32f10x.c`、`core_cm3`、`stm32f10x.h` | 无 |
| `Library/` | STM32F10x 标准外设库（ST 原版，不修改） | `Start/` |
| `Objects/` | Keil 编译产物（`.o` / `.axf` / `.map`），由构建生成，**不手工编辑** | 无 |
| `Listings/` | Keil 列表输出（`.lst` / `.map`），由构建生成，**不手工编辑** | 无 |
| `DebugConfig/` | Keil 调试器配置（下载算法、断点），由 uVision 维护 | 无 |
| `inbox/` | 未分类文件暂存 | 无 |
| `.workbuddy/rules/` | 规则细则（入口超限后按主题下沉） | 无 |
| `.workbuddy/skills/` | 项目级技能（平台自动加载） | 无 |
| `.workbuddy/memory/` | 开发事件记忆（先读索引） | 无 |
| `docs/adr/` | 决策记录 | 无 |

## 待确认目录

> 当前无 `[UNKNOWN]` 目录。新增顶层目录时在此登记，并给出「待确认问题 + 默认安全动作」。

| 目录 | 推断职责 | 状态 | 待确认问题 | 默认安全动作 |
|---|---|---|---|---|
| — | — | — | — | — |

## 新文件放置规则

- 新增外设驱动 / 算法模块 → `Hardware/`，并在 `Project.uvprojx` 的 Hardware 组登记
- 新增与硬件无关的数学工具 → `User/`（`MyMath` 库），并在 User 组登记
- 不确定分类 → `inbox/`
- 新增顶层目录 → 需确认后写入本文件
- 改职责定义 / 删条目 → 需给 diff 并确认
