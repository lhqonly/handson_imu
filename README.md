# WT901C / ReboCap 姿态驱动 MuJoCo 原型

这个原型支持两条互不影响的姿态输入路径：

- 两只 WT901C-485 通过 RS485 直接驱动两节手臂；
- ReboCap 上位机通过官方 Python SDK v2 输出完整 24 骨骼帧，可进入 15 槽位状态面板和
  全身 MuJoCo 预览；原来的左右单臂窗口仍保留。

WT901C 路径仍是固定肩点的两节手臂。ReboCap 全身窗口则是 24 骨骼的运动学预览，用于验证
数据通路，不计算动力学、人体关节力矩或机器人电机控制量。

## 先确认接线

给定链接中的 SKU 是标准版 `WT901C-485 + 多级联套装`。按当前规格，标准版使用
`9–36V` 供电，默认 `12V`；5V 是单独备注的定制版本。因此本批标准版应接
RainbowLink **底部红色 12V 端子**，不要接顶部 5V。

> 如果订单、包装或传感器标签明确写着“5V 定制版”，先停止接线，改按该版本资料处理。

RainbowLink 正放（Type-C 在上、彩色压线端子在下）时：

| WT901C 引线 | RainbowLink 底部端子 | 作用 |
|---|---|---|
| 红线 | 红色 `12V` | 传感器电源 |
| 黑线 | 最左黑色 `GND` | 电源地 |
| 黄线 | 绿色 `A` | RS485 A |
| 绿线 | 蓝色 `B` | RS485 B |

两只传感器的这四根线全部并联。底部的 `TX`、`RX` 和白色 `GND2` 都不接。
尤其注意：**IMU 黄线接绿色 A 端子，IMU 绿线接蓝色 B 端子**，不是同色相接。

完整的断电接线、地址设置和排错步骤见
[硬件接线说明](docs/hardware-setup.md)。

## 无硬件先看 MuJoCo 动起来

在项目根目录打开 PowerShell：

```powershell
uv sync
uv run imu-arm-sim demo
```

这会打开 MuJoCo，循环播放一段由虚拟 IMU 生成的抬臂和屈肘动作。关闭窗口即可退出。

无图形窗口的自检命令：

```powershell
uv run imu-arm-sim headless --duration 1 --hz 60
uv run pytest
uv run ruff check .
```

## 接入 ReboCap SDK

厂商 SDK 不随本仓库提交。请从 [ReboCap SDK 页面](https://doc.rebocap.com/zh_cn/SDK/)
下载 Python SDK v2，并将解压目录以 `rebocap_python_sdk_v2` 的名称放在工程根目录；本项目当前
使用 Python 3.12。`rebocap_cpp_sdk_v3` 仅用于核对 DLL 数据布局和未来原生桥接，不需要下载或
编译 C++ 示例即可运行当前功能。Python 版本已经覆盖当前所需的连接、姿态回调和异常断开能力；
它缺少的脚底 mesh 注册接口不影响本阶段的姿态驱动。

SDK 加载、24 骨骼解析、回调线程隔离、两手 mock 和 MuJoCo 全身映射均可独立验证。真实在线帧
需要 ReboCap Windows 上位机、接收器及厂商支持的佩戴组合；官方说明只有完成动作校准后才会
开始输出姿态。

不连接硬件时，可运行同一消费链路的确定性双手模拟：

```powershell
uv run imu-arm-sim rebocap-dashboard --source mock
```

界面按厂商上位机的暗色布局组织：左侧为 15 个物理槽位和人体状态图，右侧为嵌入式 MuJoCo
全身预览，底部严格区分 websocket、`pose24`、帧率与骨骼运动。mock 模式只把 ID 13/14 标成
“模拟注入”并驱动 `L_Wrist/R_Wrist`（索引 20/21）；SDK 模式不会点亮任何物理槽位，而是逐项
显示“SDK 未提供”。这是因为公开 DLL 没有节点配置/在线、电池、信号或 Magnet 字段，不能从
经过镜像和 IK 的骨骼姿态反推硬件状态。

### 运行 ReboCap → MuJoCo

1. 启动 ReboCap Windows 上位机，连接接收器和跟踪器，完成动作校准，并在系统配置中开启
   websocket 广播。默认端口是 `7690`；若被占用，上位机会自动改为后续端口。
2. **校准完成后保持 ReboCap 上位机运行，不要关闭或重启。** 上位机会持续广播姿态；调试时只
   启停本项目的 ReboCap → MuJoCo 程序，否则重新打开上位机后需要再次校准。
3. 打开新的 PowerShell，进入项目目录并启动真实 SDK 全身窗口：

```powershell
cd D:\0.codex_ws\imu_sim
uv run imu-arm-sim rebocap-dashboard --source sdk --port 7690
```

正常时界面会显示 WebSocket“已连接”，`pose24` 帧数持续增加，接收帧率约 60 Hz，MuJoCo 骨架
随动作变化。若实际广播端口不是 `7690`，替换命令中的端口。

需要先检查数据通路时，可在另一个 PowerShell 运行 5 秒有界诊断：

```powershell
cd D:\0.codex_ws\imu_sim
uv run imu-arm-sim rebocap-diagnose --port 7690 --duration 5
```

停止时只关闭“ReboCap → MuJoCo 数据通路”窗口，或在启动它的 PowerShell 中按 `Ctrl+C`；不要
关闭 ReboCap 上位机。

如需检查原始 24 骨骼数值，再读取一帧：

```powershell
uv run imu-arm-sim rebocap-probe --port 7690 --side right --all-joints
```

成功后会打印骨盆位移、脚底接触索引、所选上臂/前臂四元数；`--all-joints` 还会逐项打印完整
24 骨骼。原来的右臂实时窗口仍可单独启动：

```powershell
uv run imu-arm-sim rebocap-live --port 7690 --side right
```

左臂改为 `--side left`。程序默认向 SDK 请求 `BlenderCoordinate + global rotation`，得到世界系
上臂和前臂姿态，再采集 3 秒自然下垂零位。若 SDK 目录被移动，可显式传入：

```powershell
uv run imu-arm-sim rebocap-probe --sdk-path D:\path\to\rebocap_python_sdk_v2
```

完整接口、线程模型和实机验收步骤见
[ReboCap SDK 接入说明](docs/rebocap-sdk-integration.md)。

### 2026-08-25 本机 SDK 探测结果

- `rebocap.exe` 0.48.0.0 曾在 `localhost:7690` 监听；官方 Python v2 原生 `.pyd` 的
  `open()` 返回 `0`，WebSocket 升级为 `101`，证明 DLL → 上位机传输接口可以真实握手。
- 连续 5 秒姿态回调数为 `0`。当时 Windows 未枚举到 ReboCap 接收器，厂商日志最后状态是
  “接收器已断开”，所以这一步只证明 transport，不能声称两个实物追踪器已输出 `pose24`。
- 随后在上位机加载安装目录自带的 `sample_00.rebo_anim`。新诊断在 5.016 秒窗口内收到 311 个
  有效回调、0 个坏回调，观测帧率 62.00 Hz；最大变化骨骼为 `R_Wrist`（158.687°），判定
  `pose_stream_motion`。这证明厂商 DLL 的真实 `pose24` 接口会输出数据。
- 同一离线流成功驱动 `rebocap-dashboard --source sdk` 运行 5 秒，完成“上位机 → DLL → Python
  适配器 → 24 骨骼 → MuJoCo/Qt”整条消费链路验证。
- 官方支持的最小单臂模式是同侧上臂、下臂、手部共 3 点；“左手一个 + 右手一个”不是文档化
  组合。两个现有追踪器因此用于 UI/数据管线模拟，不能伪装成已完成厂商动作解算。

### 2026-08-26 实物校准后验证

- 上位机完成三点单臂校准后，10 秒内 SDK 收到 610 个合法回调、0 个坏帧，实测 61.0 Hz，且
  `pose24` 有可测运动，证明“实物 → 上位机 → DLL → 本程序”实时通路已经打通。
- Python/C++ 公开接口、DLL 导出和原始 websocket 帧均未包含 15 节点配置位掩码。物理左臂在
  上位机启用“左右镜像”后会表现为右侧虚拟骨骼运动，也直接证明不能以非单位四元数或骨骼变化
  冒充“节点已配置”。

## 接入两只真实 IMU

1. 断电，只接第一只传感器，确认其地址为 `0x50`。
2. 仍然只接一只，把第二只地址改为 `0x51`；断电后才并联两只。
3. 两只设备使用相同波特率；本机实物已配置为 `230400`。
4. 将上臂 IMU 固定在上臂中段，前臂 IMU 固定在前臂中段。盒体不能在绑带内滑动。
5. 退出维特上位机，释放 COM9；同一个串口不能被两个程序同时打开。
6. 插入 RainbowLink，在 Windows 设备管理器中确认 COM 口，然后列出串口：

```powershell
uv run imu-arm-sim ports
```

本机当前枚举结果是 `USB-Enhanced-SERIAL-A (COM9)`；RainbowLink 外壳将 RS485 标为
`RS485(A)`，所以本次使用 `COM9`。端口号在重新安装驱动或换 USB 插口后可能改变，先以
`ports` 的输出为准。读取一帧：

```powershell
uv run imu-arm-sim probe --port COM9 --baud 230400 --upper-address 0x50 --forearm-address 0x51
```

两只地址都有四元数输出后，启动实时显示：

```powershell
uv run imu-arm-sim live --port COM9 --baud 230400 --upper-address 0x50 --forearm-address 0x51
```

启动后程序等待 3 秒采集零位。在此期间：

- 身体面向正前方；
- 手臂伸直、自然下垂；
- 两只 IMU 保持静止。

固定安装角度会由零位抵消。实时循环默认以 20 Hz 依次轮询两只传感器；连续 10 次通信失败会停止，
避免画面在错误数据上继续运行。

### 本机实物验证结果

2026-08-19 使用 COM9、230400 bps、`0x50/0x51` 完成实测：

- 400 组连续轮询全部成功，CRC/超时错误为 0；
- 总线达到 98.26 组双 IMU/秒，即 196.52 次传感器读取/秒；
- 两只 IMU 顺序采样时间差中位数 5.017 ms，95 分位 5.673 ms，最大 6.513 ms；
- 两只四元数模长保持在 0.999931–0.999965；
- 同一 Modbus 帧内将四元数换算为 XYZ 角并与角度寄存器比较，两个地址最大差值均小于 0.008°，确认寄存器缩放和 `w,x,y,z` 顺序正确；
- 20 Hz MuJoCo 实时显示连续运行 30 秒，无轮询错误。

这说明当前 20 Hz 姿态显示有充分通信余量。上述数据验证的是总线稳定性；人体动作方向和安装轴仍需
通过前抬、侧抬、屈肘三个单轴动作逐项确认。

## 数据如何进入模型

```text
WT901C × 2 → RS485 / Modbus → 上臂/前臂世界四元数 → 零位校准 → MuJoCo shoulder / elbow

ReboCap 跟踪器 → USB 接收器 → Windows 上位机 → 本机 websocket → DLL / Python SDK
                                                              │
                          ┌───────────────────────────────────┴──────────────┐
                          ├─ 诊断：握手 / pose24 / 帧率 / 骨骼运动           │
                          └─ 24 骨骼运动学 → MuJoCo 全身预览 → 未来机器人重定向
```

进入本项目运动学层后，两条输入都统一为 `w, x, y, z`。ReboCap SDK 原始回调实际为
`x, y, z, w`，由 `RebocapSource` 在边界转换。肩关节直接使用上臂世界姿态；肘关节使用

```text
q_elbow = inverse(q_upper_world) * q_forearm_world
```

然后直接写入 MuJoCo `qpos` 并调用 `mj_forward`，这是姿态回放，不是由力矩驱动的动力学仿真。

## 主要文件

- `models/arm.xml`：固定肩点、上臂、前臂和 IMU 标记的 MJCF 模型。
- `src/imu_arm_sim/modbus.py`：Modbus RTU 请求、CRC 和寄存器解码。
- `src/imu_arm_sim/serial_source.py`：两地址顺序轮询。
- `src/imu_arm_sim/calibration.py`：伸直下垂零位标定。
- `src/imu_arm_sim/kinematics.py`：绝对姿态到肩/肘关节姿态。
- `src/imu_arm_sim/live_app.py`：真实串口到 MuJoCo 的实时循环。
- `src/imu_arm_sim/rebocap_source.py`：ReboCap SDK 加载、24 骨骼帧校验和线程安全读取。
- `src/imu_arm_sim/rebocap_live_app.py`：ReboCap 左/右臂到 MuJoCo 的实时循环。
- `src/imu_arm_sim/rebocap_diagnostics.py`：回调帧率、姿态变化和数据通路判定。
- `src/imu_arm_sim/rebocap_mock.py`：只驱动 ID 13/14 的确定性双手模拟源。
- `src/imu_arm_sim/rebocap_tracker.py`：15 个跟踪器槽位和 24 骨骼映射。
- `src/imu_arm_sim/rebocap_skeleton.py`：24 骨骼运动学和 MuJoCo mocap 映射。
- `src/imu_arm_sim/rebocap_dashboard.py`：厂商风格 Qt 面板和嵌入式 MuJoCo 渲染。
- `models/rebocap_humanoid.xml`：24 骨骼、15 跟踪器标记及网格地面。
- `config/sensors.example.toml`：当前推荐串口和安装参数示例。

## 当前边界

- 肩的位置固定，身体转动不会被区分；下一阶段应在胸口增加第三只 IMU。
- 目前展示姿态，不估算人体关节力矩、接触力或电机控制量。
- 磁性金属、电机和大电流线缆会影响九轴 IMU 航向；装机时要做环境标定和漂移测试。
- 两只 IMU 是顺序采样而非硬件同步。当前统一使用 230400 bps；若以后需要严格的高速动作相位一致性，仍应增加硬件同步或时间戳对齐设计。
- ReboCap 全身 MJCF 是面向数据验收的近似人体比例运动学模型，不是目标机器人模型；机器人
  URDF/MJCF、关节限位和电机重定向仍属于下一阶段。
- ReboCap 消费版 SDK 提供的是上位机解算后的骨架姿态，不是 15 颗 IMU 的原始加速度、角速度或
  人体关节力矩，也没有跟踪器 ID、配置/在线掩码、电池、RSSI、信号或磁场遥测接口。

资料来源：[WT901C-485 当前规格书](https://wit-motion.yuque.com/wumwnr/docs/tyxr19)、
[WITMOTION 官方 Modbus SDK](https://github.com/WITMOTION/WitStandardModbus_WT901C485)、
[RainbowLink V2 官方引脚与电源规格](https://wiki.dfrobot.com/tel0190/)、
[ReboCap 官方 SDK 说明](https://doc.rebocap.com/zh_cn/SDK/)、
[MuJoCo Python 官方文档](https://mujoco.readthedocs.io/en/3.11.0/python.html)。
