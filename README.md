# WT901C / ReboCap 姿态驱动 MuJoCo 原型

这个原型支持两条互不影响的姿态输入路径：

- 两只 WT901C-485 通过 RS485 直接驱动两节手臂；
- ReboCap 上位机通过官方 Python SDK v2 输出完整 24 骨骼帧，当前先选择左臂或右臂
  驱动同一个两节手臂模型。

当前范围有意保持简单：躯干和肩点固定，只还原上臂的空间姿态以及前臂相对上臂的姿态。
因此，两只 IMU 足以完成第一阶段的“抬臂、摆臂、屈伸肘”可视化；以后做全身人形映射时，
再增加躯干 IMU、关节约束和机器人重定向层。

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

到货前已经可以验证 SDK 加载、24 骨骼解析、左右臂索引、回调线程隔离和 MuJoCo 映射。真正的
在线帧还需要 ReboCap Windows 上位机运行；官方说明只有完成动作校准后才会开始输出姿态。

上位机侧准备：

1. 连接接收器和跟踪器，按上位机引导完成动作校准；也可先用上位机的离线记录播放功能验证。
2. 在系统配置中开启 websocket 广播，确认实际端口。默认是 `7690`；若被占用，上位机会自动
   改为后续端口。
3. 在项目根目录读取一帧。默认 SDK 路径就是当前下载目录：

```powershell
uv run imu-arm-sim rebocap-probe --port 7690 --side right --all-joints
```

成功后会打印骨盆位移、脚底接触索引、所选上臂/前臂四元数；`--all-joints` 还会逐项打印完整
24 骨骼。随后启动右臂实时显示：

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
WT901C × 2 ─ RS485 / Modbus ─┐
                             ├─ 上臂/前臂世界四元数 ─ 零位校准 ─ MuJoCo shoulder / elbow
ReboCap ─ 上位机 / SDK ──────┘
             │
             └─ 完整 24 骨骼帧保留给下一阶段全身重定向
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
- `config/sensors.example.toml`：当前推荐串口和安装参数示例。

## 当前边界

- 肩的位置固定，身体转动不会被区分；下一阶段应在胸口增加第三只 IMU。
- 目前展示姿态，不估算人体关节力矩、接触力或电机控制量。
- 磁性金属、电机和大电流线缆会影响九轴 IMU 航向；装机时要做环境标定和漂移测试。
- 两只 IMU 是顺序采样而非硬件同步。当前统一使用 230400 bps；若以后需要严格的高速动作相位一致性，仍应增加硬件同步或时间戳对齐设计。
- ReboCap 路线已经接收完整 24 骨骼姿态，但当前 MJCF 仍只有固定肩点的两节手臂；全身人形模型、
  机器人关节限位和 24 电机重定向属于下一阶段。
- ReboCap 消费版 SDK 提供的是上位机解算后的骨架姿态，不是 15 颗 IMU 的原始加速度、角速度或
  人体关节力矩。

资料来源：[WT901C-485 当前规格书](https://wit-motion.yuque.com/wumwnr/docs/tyxr19)、
[WITMOTION 官方 Modbus SDK](https://github.com/WITMOTION/WitStandardModbus_WT901C485)、
[RainbowLink V2 官方引脚与电源规格](https://wiki.dfrobot.com/tel0190/)、
[ReboCap 官方 SDK 说明](https://doc.rebocap.com/zh_cn/SDK/)、
[MuJoCo Python 官方文档](https://mujoco.readthedocs.io/en/3.11.0/python.html)。
