# zero-off-set-car

基于 TC264 和逐飞开源库的双电机、舵机转向摄像头循迹工程。

硬件：MT9V034、IPS 2.0寸320×240、两路1024线带方向编码器、IMU660RB、
Futaba S-U400、DRV8701E双电机驱动。引脚以本项目主板和驱动板原理图为依据。

- [代码导航](code/README.md)
- [模块状态与验证范围](code/MODULE_STATUS.md)
- [使用与校准说明](code/USER_GUIDE.md)
- [引脚复核](code/PIN_AUDIT.md)
- [核心板122脚表](code/CORE_PIN_MAP.md)

使用 AURIX Development Studio 导入本目录工程后编译。源文件主要使用GBK编码，
Markdown使用UTF-8；保留原文件编码。Debug编译产物及tmp临时文件不上传。

默认屏幕自检、电机禁用。已进行语法与主机模拟测试，尚未完成ADS/TASKING完整链接和实车校准。
不应将调试初值视为已验证车辆参数。

工程包含逐飞及英飞凌第三方代码；保留各文件原有版权与许可说明。
逐飞部分声明采用GPL-3.0，参见 [原始许可说明](libraries/doc/GPL3_permission_statement.txt)。
各第三方文件具体适用条款以其自身声明为准。
