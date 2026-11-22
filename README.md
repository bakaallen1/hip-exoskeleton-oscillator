# 驭介智能髋关节外骨骼振荡器

本项目提供驭介智能髋关节外骨骼的助力控制示例和配套课程。默认使用耦合自适应振荡器，保留双侧独立相角 PO 作为可选算法。四挡助力倍率依次为 25%、50%、75% 和 100%，满挡时每侧的命令力矩限幅为 ±15 Nm。

## 源码和编译

- [源码说明](源码/README.md)介绍算法、参数入口和板级测试。
- [Keil 工程](源码/MDK-ARM/CORE.uvprojx)面向 STM32H563VGTx，[CubeMX 配置](源码/CORE.ioc)与工程一同提供。
- 原始固件构建记录使用 Keil MDK 5.42、Arm Compiler 6.23、ARM CMSIS 6.1.0 和 Keil STM32H5xx_DFP 2.3.0。打开工程后选择 CORE 目标编译，生成的 HEX 位于 `源码/MDK-ARM/CORE/CORE.hex`。

## 固件和课件

[下载 v1.0.0](https://github.com/DRVEXO-Tech/hip-exoskeleton-oscillator/releases/tag/v1.0.0)可获取 15 Nm 固件、课程 PPTX 和 SHA-256 校验文件。固件面向本工程的 STM32H563VGTx 主控配置，刷写前请核对实际主板和接线。

## 参考文献

- Xue 等，*Adaptive Oscillator-Based Robust Control for Flexible Hip Assistive Exoskeleton*，IEEE Robotics and Automation Letters，2019。 [DOI](https://doi.org/10.1109/LRA.2019.2926678)
- 杨巍等，《基于振荡器的助行外骨骼跟随助力控制研究》，《机电工程》，2019。 [DOI](https://doi.org/10.3969/j.issn.1001-4551.2019.10.001)
- 徐铃辉等，《基于运动预测的髋关节外骨骼实时助力控制》，《机器人》，2021。 [DOI](https://doi.org/10.13973/j.cnki.robot.200557)

## 许可

[Drivers](源码/Drivers/) 内的第三方组件适用各自随附的许可。DRVEXO 自有源码当前保留原始版权声明。
