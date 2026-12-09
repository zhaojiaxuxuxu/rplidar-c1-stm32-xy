# RPLIDAR C1 + STM32F407 桌面 XY 滑台

笔记本接收随滑台运动的 C1 点云，点击目标后，以最新的两轴脉冲计数估计当前位置。每次控制更新检查直线和一组偏转方向，对候选线段做净空和行程检查。两轴可同时输出速度。局部规划器遇到死胡同可能等待或振荡，当前版本没有全局搜索或障碍物速度预测。

## 先跑桌面仿真

安装带 Tk 的 Python 3.10 或更高版本，在仓库根目录执行：

```sh
python host.py
python -m unittest -v
```

在平面图左键点选目标，或输入 X、Y 后点击「设置目标」。点击「开始运动」后，观察绿色位置轨迹与橙色回波，菱形标记是目标，滑台周围的虚线圆表示规划净空。仿真中可用右键拖动障碍物。按 Esc 或「停车」停止运动。「清除轨迹」从当前位置重新绘制，坐标基准保持有效。

右侧显示当前坐标、到目标的直线距离、指令速度和有效回波点数。硬件模式还显示四路限位掩码和扫描、遥测数据的时间间隔（距今）。位置由已发脉冲估算。实验记录带本机时间，记录目标变更、运行、受阻、停车和到达状态。

## 两个串口

C1 USB 转接器连接电脑的一个串口。上位机沿用旧演示的 pyrplidar 标准扫描接口和按圈采集方式，串口为 460800。STM32 USB FS CDC 单独连接电脑。程序可先在驱动电源断开时显示真实点云和限位状态。实物 C1 的固件版本、标准扫描支持和连续出圈质量待验证。

```sh
python -m pip install -r requirements.txt
python -m serial.tools.list_ports -v
python host.py --config bench.json --lidar COM5 --mcu COM7
```

复制 bench.example.json 为 bench.json，替换所有 null。COM5/COM7 仅为示例。width_mm 和 height_mm 是滑台参考点允许的运动范围，坐标原点为该范围左下角。每次板子复位时，先把滑台放在可重复的已知位置，将该点填写到 origin_x_mm 和 origin_y_mm。两轴正向须与坐标一致。当前版本使用手动建立基准，丢步或手动移动后须重新建立。

steps/mm = 每转整步数 × 实际细分数 ÷ 丝杆每转导程(mm)。分别实测并填写 x_steps_mm、y_steps_mm。lidar_x_mm、lidar_y_mm 为雷达中心相对滑台参考点沿台面轴的安装偏移，lidar_yaw_deg 为零度射线相对 +X 的逆时针角，angle_sign 取 +1 或 -1。用已知位置纸盒验证。每圈按最新位姿整体转换，未逐点补偿扫描期间的运动。

clearance_mm 至少包含滑台投影半径，再加定位误差、扫描延迟期间的相对移动和实测制动距离。speed_mm_s 从低速实测选取，当前固件直接设定脉冲频率，每轴上限 1000 步/秒。雷达盲区、扫描平面以外、遮挡或缺少回波的位置无法保证检测。先断开动力测限位，再做低速纸盒试验。

## 固件

```sh
python -m pip install platformio
python -m platformio run -d firmware
python -m platformio run -d firmware -t upload
```

上传使用 ST-Link。目标为 STM32F407VET6，原理图标注 8 MHz 晶振，PA11/PA12 为 USB DM/DP。核对板号、时钟、USB 枚举和引脚后开始测试。默认 commissioned=false，固件可返回遥测，拒绝运动。确认驱动器 EN 极性、方向、脉宽、上电禁能及以下接线后，在 firmware/src/main.cpp 中设置 commissioned=true 并重新构建。检查第三路驱动保持断电或禁能。

| 用途 | 原理图网络或建议接法 |
|---|---|
| X 采用 M1、Y 采用 M2 | STEP/DIR/nEN 分别为 PC9/PC8/PA8 和 PC6/PD15/PC7 |
| X−、X+、Y−、Y+ | J16 信号脚依次为 8、7、6、5，对应 PE1～PE4 |
| 无源常闭触点 | COM 分别接 J16 的 1～4 脚（3.3 V），NC 分别接上述信号脚。图中每路有 10 kΩ 下拉。实测松开为高、压下或断线为低 |

图纸依据为 Tutorial Board v1.2 第 2～4 页。电机连接器、微步跳线、电机相序、触点类型和实物针脚朝向须现场核实。分别压下四个开关，GUI 应报告掩码 0001、0010、0100、1000。任何限位都会解除使能，释放并重新 Start 后才能运动。

## USB CDC 协议与保护

ASCII 行，以 LF 结束。ARM 解锁，V seq sx sy 指定两轴有符号步频（步/秒），seq 从 1 开始严格递增，STOP 解除使能。板端每 50 ms 返回 T millis xSteps ySteps limitMask armed lastSeq。位置是已发出的脉冲数。10 kHz 定时中断生成脉冲，超过 250 ms 未收到有效速度即禁能。独立硬件看门狗监视主循环。上位机在遥测超过 200 ms、扫描超过 350 ms 或通信故障时停止控制。复位或失联后重新核对机械基准。

TODO 实机测量断 CDC、拔雷达、限位断线、阻塞主循环时的停车时间，验证最短 STEP 高低电平、方向建立时间、两轴带载不丢步速度和加减速需求。硬件运行前用逻辑分析仪验证 48 MHz USB 时钟配置和实际脉冲时序（USB 可先用枚举及连续遥测检查）。
