# 两只 WT901C-485 与 RainbowLink V2 接线说明

本文对应以下硬件：

- 两只标准版维特智能 WT901C-485；
- DFRobot RainbowLink V2 / TEL0190 USB 协议转换器；
- 一条短距离手臂 RS485 总线；本机两只设备已统一配置为 230400。

## 1. 先区分供电版本

给定天猫链接的 `skuId=5050206401817` 对应标准版“WT901C-485 + 多级联套装”。
当前官方规格书将标准版供电写为 `9–36V`、默认 `12V`；5V 接口需要下单时备注定制。
所以这里使用 RainbowLink 底部的 **12V** 输出。

旧版/通用资料中能看到 `5–36V` 或 `+5V` 接线图，它们与当前标准 SKU 存在版本差异。
不要仅凭旧图改接 5V。若实物订单或包装明确写“5V 定制版”，则不要按本文上电。

## 2. 认识 RainbowLink 端子

将 RainbowLink 外壳文字正向摆放，Type-C 接口在上，彩色压线端子在下。底部从左至右是：

```text
黑色       红色       绿色       蓝色       橙色       黄色       白色
GND        12V        A          B          TX         RX         GND2
└─ PWR OUT ┘          └ RS485 ┘             └──── RS232(B) ────┘
```

本项目只用前四个端子。`TX`、`RX`、`GND2` 都不使用；`GND2` 是 RS232 隔离地，
不能代替左侧的传感器电源地。

RainbowLink 顶部 `PWR-OUT` 针排从左至右为：

```text
12V | GND | 5V | 3V3 | GND
```

本项目不使用顶部针排。

## 3. 四根线逐一连接

所有插拔和改线都在 USB 断开的状态下进行。

| WT901C 标识 | WT901C 引线颜色 | RainbowLink 端子 | RainbowLink 压杆颜色 |
|---|---:|---|---:|
| `VCC` | 红 | `12V` | 红 |
| `GND` | 黑 | 左侧 `GND` | 黑 |
| `A` | 黄 | `A` | 绿 |
| `B` | 绿 | `B` | 蓝 |

最容易接错的是信号线：

```text
IMU 黄线 A  ──> RainbowLink 绿色端子 A
IMU 绿线 B  ──> RainbowLink 蓝色端子 B
```

请按字母，不要按线色相同来接。

## 4. 两只 IMU 的级联方式

用户草图中的 A/B 并联思路是对的，同时还要并联 VCC 和 GND：

```text
RainbowLink

12V（红端子） ─────┬──── IMU 1 红线 VCC
                    └──── IMU 2 红线 VCC

GND（黑端子） ─────┬──── IMU 1 黑线 GND
                    └──── IMU 2 黑线 GND

A（绿端子）   ─────┬──── IMU 1 黄线 A   [地址 0x50]
                    └──── IMU 2 黄线 A   [地址 0x51]

B（蓝端子）   ─────┬──── IMU 1 绿线 B
                    └──── IMU 2 绿线 B
```

优先用随附多级联线或小型分线端子，不要把两根散线强塞进同一个弹簧孔。布线尽量形成短主干或
菊花链，避免长星形分支；A/B 两根线可绞在一起，电缆在肘部留出活动余量并做应力释放。

## 5. 首次上电和地址设置

两只出厂设备很可能都使用 `0x50`。地址相同的设备不能同时接上总线，否则会同时应答并造成帧冲突。

按以下顺序操作：

1. 两只 IMU 都不接，RainbowLink 插入 USB。
2. 用万用表测底部红色 `12V` 对最左黑色 `GND`，应约为 `+12V`；极性异常就停止。
3. 断开 USB，只接准备作为上臂的 IMU；重新上电，在维特上位机中用 9600、地址 `0x50` 查询。
4. 断开 USB，只接准备作为前臂的 IMU；用维特上位机把地址从 `0x50` 改为 `0x51`。
5. 给第二只重新上电，确认只能在 `0x51` 查询到它。
6. 再次断电，按四线并联图连接两只，最后插 USB。

`0x50`、`0x51` 是十六进制地址，十进制分别是 80、81。上位机若使用十进制显示，需填 80/81。
本项目程序只读姿态寄存器，不写地址或波特率，避免误配置设备。

## 6. 固定在胳膊上的位置

- 地址 `0x50` 固定在上臂中段，不要压在肩关节或肘关节上。
- 地址 `0x51` 固定在前臂中段，不要压在肘关节或手腕上。
- 两个盒体标签朝向尽量一致，建议 `+X` 大致沿肩到手腕方向。
- 绑带应防滑但不要影响血液循环；先做低速、小幅度动作。
- 远离强磁铁、钢制大件、电机和大电流线束，并确保导线不会在抬臂时被拉扯。

程序启动时会采集 3 秒零位，能够抵消固定的安装角度差。采集时必须手臂伸直、自然下垂且保持静止。

## 7. 终端电阻和地线

手臂总线通常不足 2 米，当前 230400 bps 下先不增加 120Ω 终端电阻，并用连续采样检查 CRC。
如果以后线缆变长、提高波特率并出现 CRC 错误，再确认转换器是否已有内置终端，并只在总线两个物理末端
各放一个 120Ω；中间 IMU 不加。

两只 IMU 的黑线必须共用供电 GND。RainbowLink 的 RS485 通道是隔离的且只暴露 A/B，
不需要另接 `GND2`。

## 8. 电脑侧检查

进入项目目录后：

```powershell
uv sync
uv run imu-arm-sim ports
uv run imu-arm-sim probe --port COM9 --baud 230400 --upper-address 0x50 --forearm-address 0x51
uv run imu-arm-sim live  --port COM9 --baud 230400 --upper-address 0x50 --forearm-address 0x51
```

RainbowLink 把 RS485 标为通道 A；安装专用驱动后，Windows 名称中的 `SERIAL-A` 与之对应。
本机当前显示 `USB-Enhanced-SERIAL-A (COM9)`，所以示例使用 COM9。端口号可能变化，仍以
`ports` 的实时输出为准。

运行上述命令前要完全退出维特上位机。Windows 串口通常只能由一个程序独占打开；若看到
`PermissionError(13, 拒绝访问)`，说明 COM9 仍被其他程序占用。

若无响应，按顺序检查：

1. Windows 是否出现 COM 口，是否安装了 RainbowLink 驱动；
2. 两只传感器和程序是否都使用 230400；
3. 两只地址是否确实分别为 `0x50` 和 `0x51`；
4. 电压和极性是否正确；
5. A/B 是否接到对应字母。

只有前四项都确认后，才在完全断电状态下互换 A/B 做兼容性试验。

## 官方资料

- [WT901C-485 当前产品规格书](https://wit-motion.yuque.com/wumwnr/docs/tyxr19)
- [WT901C-485 产品资料入口](https://wit-motion.yuque.com/wumwnr/docs/nrfgkl)
- [WITMOTION WT901C-485 Modbus SDK](https://github.com/WITMOTION/WitStandardModbus_WT901C485)
- [DFRobot RainbowLink V2 / TEL0190 引脚和电源规格](https://wiki.dfrobot.com/tel0190/)
- [DFRobot RainbowLink V2 隔离说明](https://wiki.dfrobot.com/tel0190/docs/23329)
