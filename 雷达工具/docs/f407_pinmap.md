# F407 引脚表（已迁移）

> 早期版本已被最终方案取代。  
> **最终引脚表以 `C:\Users\wzj\Desktop\ICAN国赛版\主控固件\文档\接线总说明.md` 为准。**

最终方案的关键变化：

- 履带：AT8236，**TIM3_CH1–4 / PA6、PA7、PB0、PB1**，编码器 TIM2 PA0/PA1、TIM4 PB6/PB7。
- 发射：4 路 TB6612，**TIM8 PC6–PC9 + PE8–PE15 八路方向**。
- 推球：TB6612，TIM11 PB9 + PE0/PE1。
- 中心供弹：TB6612，TIM10 PB8 + PE2/PE3。
- 舵机：TIM9 PE5/PE6。
- 电池 ADC：不使用，PA4 释放。
- USART1：**PA9/PA10 → ESP32-A**。
- USART2：PA2/PA3，备用。
- USART3：PB10/PB11 → K230。
- USART4：PC10/PC11 → 雷达。
- USART5：PC12/PD2 → 调试。

雷达相关仍然不变：

- USART4 **230400 8N1**；
- **PC11 = USART4_RX，接雷达 TX**；
- **PC10 = USART4_TX，接雷达 RX**；
- RX 使用 **DMA Circular**；
- 雷达 5V 独立供电，和 F407 共地。
