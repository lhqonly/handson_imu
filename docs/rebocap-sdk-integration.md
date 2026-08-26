# ReboCap SDK 接入说明

## 当前里程碑

本阶段把 ReboCap 变成现有 MuJoCo 原型的第二种输入源，不替换已经实测通过的 WT901C
路径，并把 transport、骨架帧和物理追踪器状态分开：

```text
ReboCap 跟踪器（物理槽位由上位机管理；公开 SDK 不返回配置清单）
  → ReboCap Windows 上位机完成融合、校准和骨架解算
  → 本机 websocket（默认 7690）
  → 官方 Python SDK v2 原生回调
  → RebocapSource 复制、校验并跨线程交付最新帧
  ├→ 有界诊断：握手 / 回调 / FPS / 骨骼角变化
  ├→ 24 骨骼运动学 → 15 槽位 Qt 面板 → 嵌入式 MuJoCo 全身预览
  └→ 左臂 16/18 或右臂 17/19 → 零位校准 → 旧两节手臂窗口
```

`RebocapSource` 会完整保留每帧 24 个骨骼四元数、骨盆三维位移、脚底接触索引和时间戳。
全身预览已经消费完整 `pose24`；以后接真实人形机器人时仍不需要重新改底层 SDK 接收逻辑，
只需替换运动学预览后的重定向端口。

## 2026-08-25 真实接口探测

探测分成“当前实物状态”和“官方离线样例”两层，避免把两者混为一谈：

| 层级 | 实测 | 结论 |
|---|---|---|
| Windows 上位机 | `rebocap.exe` 0.48.0.0 曾监听 `localhost:7690` | 广播服务真实存在 |
| DLL / WebSocket | 原生 `.pyd` 的 `open()` 返回 0，HTTP upgrade 为 101 | DLL 到上位机握手成功 |
| 当前实物姿态回调 | 连续 5 秒 callback count = 0 | 两个现有追踪器没有产生 `pose24` |
| USB 接收器 | Windows 当时无 ReboCap 设备；厂商日志最后为“接收器已断开” | 上游硬件未接通 |
| 两点组合 | 官方未列出“左手 + 右手”两点模式 | 不能假定动作校准能通过 |
| 官方离线样例 | `sample_00.rebo_anim` 播放 5.016 秒，311 个窗口内有效回调、0 坏回调 | DLL 确实输出合法 payload |
| 离线样例运动 | 62.00 Hz；最大 `R_Wrist` 变化 158.687° | verdict = `pose_stream_motion` |
| 我们的全身面板 | 同一 SDK 流驱动 5 秒并正常退出 | DLL → 24 骨骼 → MuJoCo 已打通 |

官方说明必须完成动作校准后才会约 60 Hz 输出 websocket 姿态。官方列出的最小单臂模式要求
同一侧上臂、下臂、手部共 3 点。因此当前两个追踪器只用于两手模拟和 UI 开发。官方离线样例
已经证明公开 DLL 会发出真实接口数据、我们的消费者能接收；尚待到件安装的是“数据来自实物动作”
这一层，而不是 DLL ABI 或 MuJoCo 通路。

## 为什么当前用 Python SDK

当前应用本身是 Python + MuJoCo，官方 Python SDK v2 已包含 Python 3.12 x64 的 `.pyd`，并
提供本阶段需要的接口。厂商 SDK 目录受 `.gitignore` 排除；公开仓库使用者需要从官方 SDK 页面
另行下载并解压到工程根目录。

- 创建和释放 SDK 实例；
- 连接、断开本机 websocket；
- 60 Hz 姿态回调；
- 异常断开回调；
- 获取最近一帧。

如另行下载，C++ SDK v3 可放在工程根目录，用于核对 DLL ABI，或以后给 C++ 控制栈做原生桥接。
它额外暴露脚底 mesh / 骨架注册接口；本阶段不计算脚底 mesh，因此没有必要在 Python 工程旁
再维护第二条运行链路。

本地 C++ 头文件和 Python 包装层还确认了公开帧协议只有：骨盆位移、24×4 四元数、脚底接触
索引和时间戳。它没有单追踪器枚举/在线状态、硬件 ID、电量、RSSI、信号、磁场、加速度、
陀螺仪或有效位掩码。上位机 UI 能显示这些信息，不代表公开 SDK 能读取；若机器人程序必须使用，
需要厂商另行提供设备管理/接收器 SDK。

## 数据约定

官方 24 骨骼顺序在代码中固化为 `REBOCAP_JOINT_NAMES`。本模型使用：

| 侧别 | 上臂世界姿态 | 前臂世界姿态 |
|---|---:|---:|
| 左臂 | `L_Shoulder`，索引 16 | `L_Elbow`，索引 18 |
| 右臂 | `R_Shoulder`，索引 17 | `R_Elbow`，索引 19 |

双手 mock 源使用以下槽位映射：

| 跟踪器槽位 | pose24 骨骼 | 索引 |
|---|---|---:|
| 左手 ID 13 | `L_Wrist` | 20 |
| 右手 ID 14 | `R_Wrist` | 21 |

`L_Hand/R_Hand`（22/23）是末端辅助骨骼，不是独立物理追踪器。两点模拟让 22/23 的全局姿态
分别复制父节点 20/21；肩、肘等其余骨骼保持中立，避免伪造“由两手反解完整双臂”。

Python SDK 示例把回调中的每个四元数标成 `w, x, y, z`，但本地 mock websocket 注入已验证
实际 Python 回调仍是 DLL 的 `x, y, z, w` 顺序；C++ 示例也明确从第 4 个分量读取 `w`。
`RebocapSource` 在唯一的数据边界把它转换成 MuJoCo `qpos` 所需的 `w, x, y, z`，业务层不能
再次重排。

实时应用创建 SDK 时固定使用全局旋转。这样上臂和前臂都是世界姿态，现有运动学仍为：

```text
q_shoulder = q_upper_world
q_elbow = inverse(q_upper_world) * q_forearm_world
```

默认请求 `BlenderCoordinate`，让 ReboCap 输出与当前 MuJoCo 原型采用相同的右手、Z-up
工作方式。程序还会采集用户自然下垂姿态作为显示零位；实机到货后仍必须做前抬、侧抬、屈肘
三项单轴动作，确认人物朝向和显示方向，再冻结最终坐标配置。

回调时间戳有一个容易踩的差异：Python 包装层对姿态回调执行了 `tp / 1000`，回调拿到的是
秒；`get_last_msg()` 直接返回底层结果，没有执行这一步。当前实现只用回调，不混用两套时间
单位，也避开轮询与原生 websocket 线程的竞争。

## 线程和生命周期

MuJoCo viewer 必须从主循环更新，而官方 SDK 会从原生 websocket 线程回调。当前适配器遵循：

1. 原生回调只复制列表、检查长度/有限值并归一化 24 个四元数；
2. 用 `Condition` 发布“最新一帧”，不堆积历史队列；
3. 主线程通过 `wait_for_frame()` 等待新序号，再更新 MuJoCo；
4. 慢帧时自动丢弃中间旧帧，优先保持实时性；
5. 异常断开、坏帧和无帧超时分别抛出不同异常；
6. 关闭或重新连接后，旧 SDK 实例的迟到回调不会污染新连接。

## 到货前运行

SDK 原生模块加载自检：

```powershell
uv run python -c "from pathlib import Path; from imu_arm_sim.rebocap_source import load_rebocap_sdk; sdk = load_rebocap_sdk(Path('rebocap_python_sdk_v2')); print(Path(sdk.rebocap_ws_sdk.rebocap_ws_sdk_ext.__file__).resolve())"
```

输出必须以 `rebocap_ws_sdk_ext.pyd` 结尾；适配器会拒绝同名的空占位 `.py` 文件。

代码和无硬件映射验证：

```powershell
uv run pytest tests/test_rebocap_source.py tests/test_rebocap_cli.py
uv run ruff check .
uv run imu-arm-sim headless --duration 1 --hz 60
```

当前两手模拟使用与真实 SDK 相同的 `RebocapFrame → 24 骨骼 → MuJoCo` 消费链路：

```powershell
uv run imu-arm-sim rebocap-dashboard --source mock
```

mock 模式中的 ID 13/14 会标成“模拟注入”并运动，其他槽位显示“未注入”。切换到 SDK 模式后，
所有 15 个物理槽位统一显示“SDK 未提供”且不点亮；24 骨骼仍按真实 `pose24` 运动。电量、信号
和 Magnet 固定显示 `—`。这些状态表示接口证据边界，不表示设备没配置、没电或离线。

## 上位机联调

1. 启动 ReboCap Windows 上位机并连接接收器。
2. 按上位机流程完成动作校准；未校准时 SDK 连接可能成功，但不会收到姿态帧。
3. 开启 websocket 广播并查看实际端口。默认 `7690` 被占用时，上位机会自动加一。
4. 先运行 5 秒有界诊断：

```powershell
uv run imu-arm-sim rebocap-diagnose --port 7690 --duration 5
```

判定值：

| verdict | 含义 | 命令退出码 |
|---|---|---:|
| `connected_no_pose` | DLL 已握手，但观测区间没有合法回调 | 1 |
| `pose_stream_stalled` | 能读到区间开始前的缓存姿态，但观测区间没有新回调 | 1 |
| `pose_stream_static` | 有合法 `pose24`，但骨骼变化未超过阈值 | 0 |
| `pose_stream_motion` | 有合法 `pose24`，且至少一个骨骼发生可测运动 | 0 |

`--json` 可用于后续自动验收。看到 `pose_stream_motion` 只能证明上位机输出的姿态在变化；要证明
变化来自实物，还需要分别只动左/右追踪器并核对最大变化骨骼。

5. 诊断有帧后打开全身窗口：

```powershell
uv run imu-arm-sim rebocap-dashboard --source sdk --port 7690
```

6. 如需数值检查，再读取一帧完整骨架：

```powershell
uv run imu-arm-sim rebocap-probe --port 7690 --side right --all-joints
```

7. 需要旧单臂窗口时，让右臂自然下垂并启动：

```powershell
uv run imu-arm-sim rebocap-live --port 7690 --side right
```

8. 依次执行前抬、侧抬、屈肘；记录 MuJoCo 是否同向、静止时是否抖动、快速动作是否有明显延迟。
9. 切换 `--side left` 重复测试。

本机已经用安装目录中的官方 `sample_00.rebo_anim` 完成这项离线验证。其他环境也可在上位机
“离线载入”后执行同样的 `rebocap-diagnose` / `rebocap-dashboard --source sdk` 命令，复验完整
websocket 链路；离线播放速度会改变 SDK 输出帧率。

## 常见失败

| 现象 | 含义和处理 |
|---|---|
| SDK 返回码 2 | 上位机未运行、websocket 广播未开启，或端口不对 |
| SDK 返回码 3 | 上位机拒绝认证；确认客户端设置和 SDK 版本 |
| 连接成功但等待帧超时 | 通常是尚未完成动作校准，或离线播放处于暂停状态 |
| `connected_no_pose` | transport 已通、payload 未通；检查接收器、支持的佩戴组合和动作校准 |
| `pose_stream_stalled` | 曾收到姿态，但当前流已经停止；检查上位机播放/广播状态和接收器连接 |
| 端口 7690 无法连接 | 查看上位机；端口占用时它会自动切到 7691 等后续端口 |
| 原生日志中文乱码 | DLL 自己的控制台编码问题；最后一行中文适配器错误才是稳定诊断信息 |
| 手臂方向不对 | 保持 Blender 坐标，先核对人物面向；再通过三项单轴动作确定是否需要固定轴变换 |

## 全身面板实现边界

- PySide6 负责单窗口外壳；MuJoCo `Renderer` 以 960×540 离屏渲染后转成 `QImage`，不依赖
  `mujoco.viewer` 私有接口。
- SDK 采集在后台线程运行，只保留最新帧；Qt/MuJoCo 仅由主线程更新。
- 24 个独立 mocap 骨骼按近似人体比例重建位置，15 个追踪器盒始终存在；盒体透明度只表达
  当前数据源能证明的状态，不用来猜测硬件是否配置。
- mock 模式只高亮程序实际注入的 13/14；SDK 模式不高亮任何物理槽位，因为公开消息没有节点
  配置位掩码。骨骼有值或发生运动只能证明解算姿态有效，不能证明对应物理跟踪器在线。
- 这是姿态数据验收模型，不是生物力学模型；骨长、关节约束和动力学不能用于控制器结论。

## 下一阶段

- 引入目标机器人 URDF/MJCF，把人体关节旋转投影到机器人的真实关节轴和限位；
- 对 60 Hz 时间戳做丢帧统计、四元数连续性处理和插值；
- 增加安全限速、滤波和高层轨迹接口，仍不把消费级动捕数据直接接到电机低层闭环；
- 若确实需要脚底 mesh 注册或 C++ 控制栈，再启用 `rebocap_cpp_sdk_v3`。

官方资料：

- [SDK 接口与 24 骨骼顺序](https://doc.rebocap.com/zh_cn/SDK/)
- [支持的跟踪器佩戴组合](https://doc.rebocap.com/zh_cn/tutorial/instroction_for_straps.html)
- [上位机可见的硬件信息](https://doc.rebocap.com/zh_cn/ui_help_doc/info.html)
- [websocket 广播端口说明](https://doc.rebocap.com/zh_cn/ui_help_doc/control/config.html)
- [动作校准、帧缓存与离线播放](https://doc.rebocap.com/zh_cn/ui_help_doc/control/connect.html)
