# 驭介智能振荡器开源工程

本工程是驭介智能髋关节外骨骼的振荡器示例，基于 STM32H5 底层例程扩展。仓库保留原有 `Drivers`、`Device`、`Platform`、`APP`、`Sys` 和 `User_Data` 分层，新增控制代码按算法、状态机、应用、界面和测试独立组织。

当前默认运行耦合自适应振荡器，满挡力矩上限为双侧 ±15 Nm。电驱双击切换四挡，依次为 25%、50%、75% 和 100%，四颗蓝灯显示当前挡位。双侧独立相角 PO 已保留为可选算法，但尚未完成同等强度的穿戴测试。

## 从这里开始

1. 用 Keil MDK 打开 `MDK-ARM/CORE.uvprojx`。
2. 保持 `Core/Src/main.c` 中 `HIP_EXO_CONTROL_ALGORITHM_SELECT` 为 `1U`，这是当前调好的耦合算法。
3. 首次上机先使用一挡，并确认左右角度、速度、候选力矩、启停状态和最终下发力矩方向。
4. 参数只在 `Core/Src/main.c` 顶部调整；每项注释给出了调大、调小的直接影响。

## 目录

| 目录 | 内容 |
|---|---|
| `Algorithm/CoupledAosc` | 当前主用的耦合自适应振荡器与差模相位闭环 |
| `Algorithm/IndependentPhase` | 双侧独立相角 PO，以及仅供板测对照的实验性基线代码 |
| `Control/StartStop` | 起步、助力、S 形卸力、静止等待和快速重启状态机 |
| `Application/Core` | 零点、电机生命周期、算法选择、力矩合成和应用主循环 |
| `Application/UI` | 挡位同步与四颗蓝灯显示，不参与步态判断 |
| `Tests/Board` | 无力矩、固定力矩、合成步态和双算法观测等板级测试 |
| `User_Data` | 原例程用户接口及兼容入口 |

## 算法来源

- 耦合自适应振荡器基于 Xue 等 2019 年 IEEE Robotics and Automation Letters 论文 *Adaptive Oscillator-Based Robust Control for Flexible Hip Assistive Exoskeleton*，并加入本工程的差模相位闭环、连续命令相位和幂次正弦力矩模板。自适应频率理论参考 Righetti、Buchli、Ijspeert 2006。
- 双侧独立相角 PO 取自杨巍等 2019 年《基于振荡器的助行外骨骼跟随助力控制研究》。本工程完成了双侧独立移植，但尚未进行与主用耦合算法同等深度的实机调参。

论文公式与代码并非逐行等价。坐标方向、传感器来源和力矩模板请结合相应算法实现与参数注释核对。

## 当前边界

已完成工程移植、主用耦合算法调参、启停状态机、四挡灯光、零点和串口观测。独立 PO、实验性基线 Hopf 和部分板测模式属于保留或实验功能。现有反馈超时和启停处理是基础风险控制，不构成功能安全论证；正式产品仍需补充失效分析、急停链路、多人验证和认证工作。
