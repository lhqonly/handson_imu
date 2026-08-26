# 双 WT901C-485 姿态驱动 MuJoCo 原型

这是一个独立的 WT901C-485 验证项目：两只 IMU 通过同一条 RS485 总线连接电脑，分别测量上臂和前臂姿态，并实时驱动 MuJoCo 中固定肩点的两节手臂。

当前阶段验证的是以下链路：

```text
WT901C-485 × 2 → RS485 / Modbus RTU → USB / COM 口
                  → 上臂、前臂世界四元数 → 零位校准
                  → 肩关节、肘关节姿态 → MuJoCo 可视化
```

本项目目前只做姿态读取和运动学回放，不估算人体关节力矩、接触力或机器人电机控制量。

## 已验证的硬件配置

- 上臂 IMU：地址 `0x50`；
- 前臂 IMU：地址 `0x51`；
- 两只 IMU 波特率：`230400 bps`；
- 转换器：DFRobot RainbowLink V2 / TEL0190；
- 本机 RS485 通道：`USB-Enhanced-SERIAL-A (COM9)`；
- IMU 型号：标准版 WT901C-485，多级联接法。

`COM9` 是本机当前枚举结果，换 USB 插口或重新安装驱动后可能变化。每次连接都应先运行 `ports`，以实际输出为准。

## 接线

标准版 WT901C-485 的当前规格为 `9–36V` 供电、默认 `12V`。本项目使用 RainbowLink 底部的 12V 电源输出；如果订单、包装或传感器标签明确写着“5V 定制版”，不要按这里的 12V 接法上电。

RainbowLink 正放时，Type-C 在上，彩色压线端子在下：

| WT901C 引线 | RainbowLink 底部端子 | 作用 |
|---|---|---|
| 红线 | 红色 `12V` | 传感器电源 |
| 黑线 | 最左黑色 `GND` | 电源地 |
| 黄线 | 绿色 `A` | RS485 A |
| 绿线 | 蓝色 `B` | RS485 B |

两只 IMU 的 VCC、GND、A、B 四根线全部并联。底部的 `TX`、`RX` 和白色 `GND2` 不接。

尤其注意：**IMU 黄线接绿色 A 端子，IMU 绿线接蓝色 B 端子**，应按信号字母接线，不能按线色相同来接。

完整的断电接线、地址设置、终端电阻和排错步骤见 [硬件接线说明](docs/hardware-setup.md)。

## 环境安装与无硬件自检

在项目根目录打开 PowerShell：

```powershell
cd D:\0.codex_ws\imu_sim
uv sync
```

先用虚拟 IMU 检查 MuJoCo 模型和运动学：

```powershell
uv run imu-arm-sim demo
```

程序会循环播放抬臂和屈肘动作，关闭 MuJoCo 窗口即可退出。无图形窗口的自检命令为：

```powershell
uv run imu-arm-sim headless --duration 1 --hz 60
uv run pytest
uv run ruff check .
```

## 接入两只真实 IMU

首次配置地址时不能同时连接两只出厂设备，因为它们可能都是 `0x50`：

1. 断电，只接准备安装在上臂的 IMU，确认地址为 `0x50`。
2. 断电，只接准备安装在前臂的 IMU，把地址改为 `0x51`。
3. 确认两只设备都使用 `230400 bps`，再断电并联。
4. 将 `0x50` 固定在上臂中段，将 `0x51` 固定在前臂中段；盒体不能在绑带内滑动。
5. 完全退出维特上位机，释放串口。同一个 COM 口通常不能被两个 Windows 程序同时打开。
6. 插入 RainbowLink，列出串口：

```powershell
uv run imu-arm-sim ports
```

本机使用 RainbowLink 的 RS485(A) 通道，因此当前对应 `COM9`。读取两只 IMU 的一帧四元数：

```powershell
uv run imu-arm-sim probe --port COM9 --baud 230400 --upper-address 0x50 --forearm-address 0x51
```

也可以读取设备角度寄存器，用于独立排查数据：

```powershell
uv run imu-arm-sim probe --port COM9 --baud 230400 --upper-address 0x50 --forearm-address 0x51 --mode angles
```

两只地址都有稳定输出后，启动实时 MuJoCo 显示：

```powershell
uv run imu-arm-sim live --port COM9 --baud 230400 --upper-address 0x50 --forearm-address 0x51
```

实时循环默认依次轮询两只 IMU，刷新率为 `20 Hz`。需要调整或进行有界运行时可使用：

```powershell
uv run imu-arm-sim live --port COM9 --baud 230400 --upper-address 0x50 --forearm-address 0x51 --poll-hz 50 --timeout 0.2 --calibration-delay 3 --duration 30
```

当前实测总线对 50 Hz 双 IMU 轮询有通信余量，但常规验证仍建议先从默认 20 Hz 开始。

## 零位校准和佩戴

`live` 启动后默认等待 3 秒采集零位。在此期间：

- 身体面向正前方；
- 手臂伸直、自然下垂；
- 两只 IMU 保持静止；
- 盒体与绑带不能发生相对滑动。

零位可以抵消固定的安装角度差，不能补偿运行中的绑带滑动。两个盒体标签朝向应尽量一致，建议 `+X` 大致沿肩到手腕方向。绑带应防滑但不能影响血液循环，初次试验只做低速、小幅度动作。

姿态数据进入运动学层后统一为 `w, x, y, z` 四元数。肩关节使用上臂世界姿态，肘部相对姿态按下式计算：

```text
q_elbow = inverse(q_upper_world) * q_forearm_world
```

校准后的姿态直接写入 MuJoCo `qpos` 并调用 `mj_forward`。因此当前画面是姿态回放，不是由质量、力和力矩积分得到的动力学仿真。

## 本机实物验证结果

2026-08-19 使用 COM9、230400 bps、地址 `0x50/0x51` 完成实测：

- 400 组连续双 IMU 轮询全部成功，CRC/超时错误为 0；
- 总线达到 98.26 组双 IMU/秒，即 196.52 次传感器读取/秒；
- 两只 IMU 顺序采样时间差中位数 5.017 ms，95 分位 5.673 ms，最大 6.513 ms；
- 两只四元数模长保持在 0.999931–0.999965；
- 将同一 Modbus 帧中的四元数换算为 XYZ 角，再与角度寄存器比较，两个地址的最大差值均小于 0.008°，确认寄存器缩放和 `w, x, y, z` 顺序正确；
- 20 Hz MuJoCo 实时显示连续运行 30 秒，没有轮询错误。

这些结果验证了当前 RS485 数据链路、协议解码和实时显示的稳定性。人体动作方向与安装轴还应通过前抬、侧抬、屈肘三个单轴动作逐项确认。

## CLI 命令

| 命令 | 用途 |
|---|---|
| `imu-arm-sim demo` | 使用虚拟 IMU 打开 MuJoCo 手臂演示 |
| `imu-arm-sim headless` | 无窗口验证模型和运动学 |
| `imu-arm-sim ports` | 列出 Windows 串口 |
| `imu-arm-sim probe` | 轮询两个 WT901C 并打印一帧 |
| `imu-arm-sim live` | 使用两个 WT901C 实时驱动 MuJoCo |

查看某个命令的完整参数：

```powershell
uv run imu-arm-sim live --help
```

## 主要文件

- `models/arm.xml`：固定肩点、上臂、前臂和 IMU 标记的 MJCF 模型；
- `src/imu_arm_sim/modbus.py`：Modbus RTU 请求、CRC 和寄存器解码；
- `src/imu_arm_sim/serial_source.py`：通过同一串口顺序轮询两个地址；
- `src/imu_arm_sim/calibration.py`：伸直下垂零位标定；
- `src/imu_arm_sim/kinematics.py`：绝对姿态到肩、肘关节姿态；
- `src/imu_arm_sim/live_app.py`：真实串口到 MuJoCo 的实时循环；
- `src/imu_arm_sim/mujoco_app.py`：虚拟数据演示和无窗口验证；
- `config/sensors.example.toml`：推荐串口、设备地址和安装参数示例；
- `docs/hardware-setup.md`：完整接线和硬件排错说明。

## 安全提示和当前边界

- 所有接线、换线和设备并联操作都必须先断开 USB 电源；上电前检查电压、极性和 A/B。
- 不确定 IMU 是否为标准 12V 版时不要上电，应先核对实物标签和订单规格。
- 若出现 `PermissionError(13, 拒绝访问)`，先关闭维特上位机或其他占用 COM9 的程序，不要反复插拔带电接线。
- 手臂总线当前较短，230400 bps 下先不额外增加 120Ω 终端电阻；只有线缆变长并出现 CRC 错误时，才核对转换器内置终端，并在总线两个物理末端配置终端电阻。
- 当前两只 IMU 是顺序采样，不是硬件同步。快速动作存在约数毫秒的两传感器采样偏差；严格的动力学或高速控制需要硬件同步或时间戳对齐。
- 肩的位置固定，身体转动无法与手臂运动完全区分；扩展全身运动学时需要增加躯干参考 IMU。
- 磁性金属、电机和大电流线缆会影响九轴 IMU 航向；装到外骨骼或机器人附近后必须重新做环境标定和漂移测试。
- 当前输出只适合可视化和算法验证，不能未经关节限位、滤波、故障检测和安全状态机直接驱动机器人电机。

## 官方资料

- [WT901C-485 当前产品规格书](https://wit-motion.yuque.com/wumwnr/docs/tyxr19)
- [WT901C-485 产品资料入口](https://wit-motion.yuque.com/wumwnr/docs/nrfgkl)
- [WITMOTION WT901C-485 Modbus SDK](https://github.com/WITMOTION/WitStandardModbus_WT901C485)
- [DFRobot RainbowLink V2 / TEL0190 引脚和电源规格](https://wiki.dfrobot.com/tel0190/)
- [MuJoCo Python 官方文档](https://mujoco.readthedocs.io/en/3.11.0/python.html)
