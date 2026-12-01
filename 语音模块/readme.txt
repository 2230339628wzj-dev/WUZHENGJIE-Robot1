1. For detailed information about the SDK's components, features, and development, please refer to the SDK documentation for the corresponding chip series in the Software Development section of the Docume
   Taking CI13060 as an example, the reference link is as follows: https://document.chipintelli.com/%E8%BD%AF%E4%BB%B6%E5%BC%80%E5%8F%91/SDK/CI130X%E8%8A%AF%E7%89%87SDK/CI-SDK-Offline/

2. If you need to modify and adjust the relevant algorithm parameters in the SDK, please refer to the SDK documentation for the corresponding chip series in the Software Development section of the Documentation Center.
   Taking AEC as an example, the reference link is as follows:：https://document.chipintelli.com/%E8%BD%AF%E4%BB%B6%E5%BC%80%E5%8F%91/SDK/CI130X%E8%8A%AF%E7%89%87SDK/components/%E5%9B%9E%E5%A3%B0%E6%B6%88%E9%99%A4%E4%BD%BF%E7%94%A8%E8%AF%B4%E6%98%8E/

3. If the firmware size exceeds the flash capacity of the selected chip, please try again after switching to a smaller acoustic model, reducing the number of command words or voice prompts, or using a chip with larger flash capacity.

4. If algorithms are enabled, the system provides relatively less memory space for language model. To ensure normal recognition operation, please reduce the number of command words.


The firmware communication protocol is as follows:
你好小亚:AA 55 03 00 FB:AA 55 03 00 FB
增大音量:AA 55 04 00 FB:AA 55 04 00 FB
减小音量:AA 55 05 00 FB:AA 55 05 00 FB
最大音量:AA 55 06 00 FB:AA 55 06 00 FB
中等音量:AA 55 07 00 FB:AA 55 07 00 FB
最小音量:AA 55 08 00 FB:AA 55 08 00 FB
开启播报:AA 55 09 00 FB:AA 55 09 00 FB
关闭播报:AA 55 0A 00 FB:AA 55 0A 00 FB
上旋球:AA 55 00 01 FB:AA 55 00 01 FB
下旋球:AA 55 00 02 FB:AA 55 00 02 FB
左旋球:AA 55 00 03 FB:AA 55 00 03 FB
右旋球:AA 55 00 04 FB:AA 55 00 04 FB
默认模式:AA 55 00 05 FB:AA 55 00 05 FB
开始发射:AA 55 00 06 FB:AA 55 00 06 FB
停止:AA 55 00 07 FB:AA 55 00 07 FB
快一点:AA 55 00 08 FB:AA 55 00 08 FB
慢一点:AA 55 00 09 FB:AA 55 00 09 FB
双人模式:AA 55 00 0C FB:AA 55 00 0C FB
单人模式:AA 55 00 0D FB:AA 55 00 0D FB
换人:AA 55 00 0E FB:AA 55 00 0E FB
前进:AA 55 00 10 FB:AA 55 00 10 FB
后退:AA 55 00 11 FB:AA 55 00 11 FB
左转:AA 55 00 12 FB:AA 55 00 12 FB
右转:AA 55 00 13 FB:AA 55 00 13 FB
往左边一点:AA 55 00 14 FB:AA 55 00 14 FB
往右边一点:AA 55 00 15 FB:AA 55 00 15 FB
抬头:AA 55 00 20 FB:AA 55 00 20 FB
低头:AA 55 00 21 FB:AA 55 00 21 FB
上压力:AA 55 00 16 FB:AA 55 00 16 FB
鸭梨山大:AA 55 00 17 FB:AA 55 00 17 FB
吴俊磊:AA 55 00 26 FB:AA 55 00 26 FB
叼毛:AA 55 00 27 FB:AA 55 00 27 FB
控制题:AA 55 00 28 FB:AA 55 00 28 FB
电赛:AA 55 00 29 FB:AA 55 00 29 FB
模块连接提示:AA 55 00 2A FB:AA 55 00 2A FB
手机连接提示:AA 55 00 2B FB:AA 55 00 2B FB
甘诚煜:AA 55 00 3B FB:AA 55 00 3B FB
<欢迎语>:AA 55 01 00 FB:AA 55 01 00 FB
<休息语>:AA 55 02 6F FB:AA 55 02 00 FB
