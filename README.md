# Embody Small Term · STM32 迷宫小车

基于 NUCLEO-F446RE 的差速小车，支持坐标跑点、迷宫自主探索和返程。STM32 在车上读取双轮编码器、MPU6050 和 RPLIDAR C1，执行轮速 PID、定位、规划及避障。电脑通过 HC-04BLE 查看遥测、地图和故障，并下发参数和指令。

## 功能

- **坐标跑点**根据输入的目标坐标对准车头，抵达目标时停车。
- **迷宫导航**在 5 cm 细栅格代价地图上使用 A*，优先走已确认可通行的出口路线。出口尚不可达时通过 Frontier 聚类选择并锁定探索目标。轻量级 DWA 负责前瞻跟踪和局部避障，Scan-to-Map ICP 将雷达扫描匹配到已有地图以修正位姿。到达出口后暂停 1.5 秒，再自动返回起点。
- **雷达与安全保护**过滤孤立雷达回波，支持雷达安装偏角补偿和障碍膨胀。车载近障保护独立限制前进和转向。
- **本地网页控制台**显示小车位姿、轮速、轨迹、雷达点、障碍及膨胀区。可以查看传感器在线状态和指令回执，在线设置速度、PID、网格参数及出口。小车启动迷宫任务后可独立运行。

## 硬件与接线

| 模块 | STM32 信号 |
| --- | --- |
| NUCLEO-F446RE | 主控及板载 ST-LINK |
| D157B / AT8236 电机驱动 | 右电机 PB6 / PA1，左电机 PB7 / PB8 |
| 双轮正交编码器 | 左轮 PA6 / PA7，右轮 PC6 / PC7 |
| MPU6050、SSD1306 OLED | 共用 I²C3，SCL PA8、SDA PC9 |
| RPLIDAR C1 | USART1，板端 TX PA9、RX PA10，460800 baud |
| HC-04BLE | USART3，板端 TX PC10、RX PC11，115200 baud |

详细排针编号、共地、电源及联调顺序见[接线与调试手册](README_Day4.md#现有接线核对)。底盘的轮径、轮距和编码器每圈计数在 [nav_config.h](Core/Inc/nav_config.h) 中配置。

## 编译与烧录

1. 克隆本仓库。在 STM32CubeIDE 中选择 **File → Import → General → Existing Projects into Workspace**，选择克隆后的根目录，导入 **CodingDay4_F446**。
2. 项目选择 **Debug** 配置，执行 **Project → Build Project**。生成的固件为 `Debug/CodingDay4_F446.elf`，工程随附 CMSIS、STM32 HAL 和 FreeRTOS 源码。
3. 确认 D157B 电机电源已断开，通过 Nucleo 的 ST-LINK USB 连接电脑，用 CubeIDE 的下载／调试功能烧录。上电时保持蓝色 B1 按键松开。

## 启动网页控制台

在带蓝牙的电脑上安装 Bleak，从项目根目录启动监控服务。

```bash
python -m pip install bleak
python tools/web_monitor.py
```

打开 [本地控制台](http://127.0.0.1:8765/)，设备名填写 **HC-04BLE**，点击「连接」。等到页面显示「遥测正常」和「扫描在线」再运行小车。Python 进程负责 BLE 连接，浏览器通过本地服务与它通信。若手机或桌面监控已连接模块，先断开那个客户端。

也可以通过以下命令运行桌面监控。

```bash
python tools/monitor.py --ble HC-04BLE
```

### 默认参数

固件默认使用 **8 方向**、**0.180 m 膨胀半径**和 **0.320 m/s 线速度上限**。轮速 PID 默认为 Kp 1.500、Ki 3.000、Kd 0.000，雷达安装偏角为 0.00°。网页保留 0.700 m 格距作为参数回显，A* 的规划分辨率为 0.050 m。

网页预填起点 (0.350, 0.350) m、出口 (3.150, 3.150) m 和起始车头方向 +Y。坐标与朝向核对后，通过网页下发到小车。

### 跑点与迷宫

- **跑点**时把车放在空旷场地的原点，让车头朝 +Y，依次发送 `ZERO` 和 `GOTO,0,0.300`，可测试前进 30 cm。
- **走迷宫**前停车下发导航参数和起终点，核对坐标及实物车头方向。将车摆到起点，确认状态为 `READY`，再点击「开始探索」。地图中的红色是障碍，橙色是障碍膨胀区，出口应放在实际可通行的位置。
- **停车**时点击网页的 `STOP`，或在车上按 B1。修改参数后查看车载回执，确认设置已生效。

| 指令示例 | 用途 |
| --- | --- |
| ZERO | 清零坐标，航向设为 +Y |
| GOTO,0,1.400 | 跑到指定 X/Y 坐标（米） |
| MAZE,0.350,0.350,3.150,3.150,+Y | 配置迷宫起点、出口和起始朝向，请替换为实测值 |
| NAV,8,0.700,0.180 | 设置 5 cm 规划栅格的邻接方向（4 或 8）、保留格距参数（0.100–1.400 m）及障碍膨胀半径（米） |
| DRIVE,0.320,1.500,3.000,0.000 | 设置线速度上限（0.050–1.000 m/s）及 Kp / Ki / Kd（各 0–5） |
| LIDAR,0.00 | 设置雷达安装偏角（度），逆时针为正，可按实测调整 |
| GOAL,3.150,3.150 | 已配置迷宫时单独修改出口 |
| START / RETURN / STOP | 开始探索／用已有地图返回／停车 |

网页故障码中，F0 表示正常，F1 为雷达数据异常，F2 为编码器或轮速异常，F3 为规划失败或超时，F4 为任务超时，F5 为蓝牙链路异常，F6 为近障保护，F7 为控制周期异常，F8 为路径跟踪偏离。

## 源码与测试

| 路径 | 内容 |
| --- | --- |
| [Core/](Core/) | STM32 固件、外设与底盘控制、导航和通信 |
| [Drivers/](Drivers/)、[Middlewares/](Middlewares/) | CMSIS、STM32 HAL、FreeRTOS |
| [tools/](tools/) | BLE 桥接服务、网页及桌面监控 |
| [tests/](tests/) | 主机端导航和迷宫规划测试 |
| [README_Day4.md](README_Day4.md) | 完整接线、联调流程和遥测协议 |

以下命令用 GCC 编译并运行主机测试。

```bash
gcc -std=c11 -Wall -Wextra -Werror -I Core/Inc tests/test_navigation.c Core/Src/navigation.c -lm -o test_navigation.exe
gcc -std=c11 -Wall -Wextra -Werror -I Core/Inc tests/test_maze.c Core/Src/maze.c Core/Src/navigation.c -lm -o test_maze.exe
./test_navigation.exe
./test_maze.exe
```

三方组件的许可随源码保留在各组件目录。
