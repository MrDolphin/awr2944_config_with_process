# P4.3 AWR2944P 板端距离剖面与 J9 RPF1 固件规格

## 交付与工具链

本交付为固件设计与[参考 C 补丁草案](../../firmware/awr2944p_rpf1_patch/README.md)。Windows 宿主机已找到 `C:/ti/mmwave_mcuplus_sdk_04_07_02_01`、SysConfig 1.23.0 和 UniFlash 9.5.0。当前会话在 `PATH` 未找到 `gcc`、`clang`、`cl.exe`、Arm GCC/`armclang`、TI `tiarmclang` 或 C6000 `cl6x`，也未在 `C:/ti` 找到这些编译器。本轮未进行板端交叉编译、烧录或 J9 实测。

以 SDK 04.07.02.01 的 AWR2x44P TDM ENET 工程为集成起点。构建依赖依据该版本的 `scripts/windows/setenv.bat` 与 `checkenv.bat` 确定。换版本时重新核对依赖及入口。

| 环节 | 所需依赖 |
| --- | --- |
| MSS / Cortex-R5F | CCS 20.1 工具目录与其 Bin、Cygwin 工具、GNU Make（`gmake`）、TI Arm LLVM `tiarmclang` 4.0.2.LTS 及配套链接器和 C 运行库。 |
| DSS / C66x | TI C6000 Code Generation Tools 8.3.13（`cl6x`）、DSPLIB 3.4.0.0、MATHLIB 3.1.2.1 与 C66x 运行库。启用 C99 并链接 `log2`、`sqrt`、`floor`。 |
| 驱动及构建配置 | `mmwave_mcuplus_sdk` 04.07.02.01、AWR2x44P MCU+ SDK 10.02.00.04、SysConfig 1.23.0。ENET 目标的 FreeRTOS、Enet LLD/CPSW、MDIO/DP83867 PHY、lwIP `netconn` 和 Enet DMA。生成 MSS、DSS SysConfig 文件并分配 HWA、EDMA、RTI、IPC 及 L3 区域。 |
| 映像及验证 | mmWave DFP 02.04.18.01 的 `xwr2x4xp_radarss_metarprc.bin`、SDK `elf2rprc.js` 和 `multicoreImageGen.js` 及 SysConfig 的 Node.js。HS 签名按 SDK 配置准备 Python、签名脚本依赖及匹配的签名材料。UniFlash、板上 USB 串口及烧录跳线，或 CCS/XDS110 调试链路。 |

交叉编译、烧录与实机测试归入 H3。提交给 H3 的记录包括 SDK/编译器版本、构建日志与 MSS/DSS 链接映射、镜像哈希、实机模式和 CFG、板端时标与丢剖面计数、主机抓包及 RPF1 解码统计。

## 采集链路与模式

当前基线的 UART 数据口为 3.125 Mbps。按 8N1 计算，串口数据上限约 312.5 kB/s，低于 400 条/s、512 格剖面所需的 420 kB/s RPF1 载荷。全量链路还承担 2D Doppler FFT、CFAR、AoA 和点云输出成本。P4.3 目标为 400–800 条/s，即 2.5–1.25 ms/剖面。每条对应一次独立 RF 采集，具体周期受 chirp 周期、HWA/EDMA 和任务执行时间约束。

| `rpf1StreamCfg <模式>` | 数据路径 |
| --- | --- |
| `0`（上电默认） | 沿用 mmw_demo 全量处理和 UART TLV 输出。 |
| `1`（轻帧） | 固定一个 TX、开启四个 RX，每个轻帧取一个采集 chirp。HWA 对四路执行窗口化 Range FFT。EDMA 完成后读取复数距离格并相干合成，输出一条 Q9 剖面。RPF1 路径跳过 Doppler、CFAR 和 AoA。 |
| `2`（短多普勒兼容） | 固定一个 TX、四个 RX，每帧保留短慢时间序列，第一轮预算按 8 chirps。对每个 RX 做短 Doppler FFT，保留复数结果。在每个距离格和 Doppler 格先做四路相干合成，再按能量最大值选出该距离格的输出。输出周期为整组 chirp 的周期。RPF1 路径停在投影，跳过 CFAR 和 AoA。 |

模式 1 和 2 要求从 `sensorStop` 状态配置。启动前由 MSS 核对 TX/RX、实际导出的距离格数、FFT 缩放和周期预算，把模式与权值下发给 DSS；不满足时拒绝启动。默认保留 UART 控制口。两种 RPF1 模式的默认数据口为 J9，避免将同一剖面重复送入 UART 数据口。需要 H3 测试 UART 点云并发时另建对照配置并实测任务裕量。

### 四路相干合成与量化

对距离格 `k`，`Y[k] = sum_{r=0..3} W_r * X_r[k]`。模式 2 先求 `Y[d,k]`，随后取 `P[k] = max_d |Y[d,k]|²`。相干增益按四路同相等幅回波与独立、等白噪声计算，信号功率为单路的 16 倍，噪声功率为 4 倍，理论信噪比增益 `10 log10(4) ≈ +6.02 dB`。安装、频率、权值和目标方向均可改变实测增益。

`RangeRxCalibration` 按板卡 RX 通道顺序提供四个 Q15 复权值，每一分量解释为 `int16 / 32768`。固定 TX 后，用已知方位参考目标的复回波估计增益和相位差。将相位差的负值作为权值相位，用权值模长补偿相对幅度。权值超量程时统一缩放，保留全局缩放和标定编号。参数随板卡、TX、频段和 RX 映射保存，在采集启动时一次性装载。等权 `[32767 + 0j] × 4` 可用于台架初通。参考实现用 64 位整数累加实部、虚部乘积，应用 Q15 除数后再求能量。

两种模式的线缆值均为 `clamp(round(512 * log2(|Y[k]|)), 0, 65535)`。投影使用 `sqrt(P[k])` 得到幅值。量化采用最接近整数、半格向上，小于或等于一个幅值单位（包括零）输出 0。主机用 `polar_intensity_dsp.TI_Q9_DB_PER_COUNT = 20 * log10(2) / 512` 将计数差换算为相对幅度 dB。HWA FFT 缩放、窗增益、慢时间相干积累和 RX 标定改变幅值参考，H3 应保存两种模式的统一缩放记录。量化值为相对强度，绝对功率需要单独标定。

## SDK 挂载点

1. **MSS CLI 和配置。** 基线目录为 `ti/demo/awr2x44P/mmw_tdm`。在 `mss/mmw_cli.c` 的 `MmwDemo_CLIInit` 注册 `rpf1StreamCfg`，用钩子的 `rpf1_stream_cfg` 解析，返回有效模式后更新 MSS 配置。通过现有 DPM pre-start 配置路径向 DSS 传输显式模式和校准表。启动时核对 ENET 目标已启用，否则拒绝模式 1/2。`DPC_ObjDet_preStartConfig` 为 RPF1 分支单独配置 Range DPU、L3 cube 和 HWA/EDMA，核对每帧 chirp 数、每事件 chirp 数与 HWA 循环次数。模式 1 跳过依赖多 chirp 的 Doppler、CFAR 和 AoA 参数校验及缓冲分配。旧 CLI 与数据 UART 在模式 0 保持原行为。
2. **采集时标。** 在 `mss/mss_main.c` 的采集事件适配层，从 R5F 的保留 RTI 自由运行计数器锁存 tick 与 64 位 `sequence`。以硬件帧起始捕获为首选。如果仅能用对应帧事件的 ISR 锁存，记录相对于 RF 起点的延迟和抖动。核对 SDK RF 事件语义后选取事件，按帧/子帧标识把事件与距离 FFT 结果配对，错配时丢弃并增计数。RTI 使用固定时钟，按实测配置频率换算 `acquisition_ns = floor(ticks * 10^9 / tick_hz)`。32 位计数器通过溢出 ISR 扩展并处理读数与溢出并发，或采用可原子读取的宽计数器。采集和发送任务的 `now_ns` 使用同一 RTI 时域。启动和重连时保留该上电周期的计数方向，板卡重启后主机开启新时钟会话。板端标记 `TIME_DEVICE_MONOTONIC = 1`，无板端编码器时写 `yaw_millideg = -1`、`angle_source = SOURCE_UNKNOWN = 0`。
3. **DSS/DPC 导出。** 在 `dss/dss_main.c` 的 DPM 执行与结果交接处新增 RPF1 描述符分支。TDM DPC 的入口为 `ti/datapath/dpc/objectdetection/objdethwa/src/objectdetection.c` 中 `DPC_ObjectDetection_execute`。在成功返回 `DPU_RangeProcHWA_process()`、最后 chirp 与相关 EDMA 写入均完成后挂接。按 `DPIF_RADARCUBE_FORMAT_1` 的 `[TX][chirp][RX][range]` 索引及 TI 复数的 `imag`/`real` 顺序提取，整理为参考 DSP 接口的 `[range][RX]`。兼容模式按慢时间计算复数频格，可从可用的 HWA/DPU 复数输出取数，或增加短 FFT。现有检测矩阵已做天线聚合，不能用于恢复四路相位。若后续选 DDMA，重新核对 `objdethwaDDMA/src/objectdetection.c` 的压缩、布局和各 TX 分离点。
4. **L3 乒乓。** 每个槽存一条量化剖面，加序号、采集时标关联信息和格数。生产侧只写空闲槽，完成后写回缓存并经 DPM/IPC 发布槽号。接收侧按芯片地址映射和缓存一致性要求失效对应缓存，网络任务复制后返回释放确认。无空闲槽时丢弃当前剖面并保留序号缺口。模式 1/2 的 DPC 早返回必须完成子帧切换、令牌释放及 HWA/EDMA 重装。参考现有 `DPC_OBJDET_IOCTL__DYNAMIC_EXECUTE_RESULT_EXPORTED` 的状态迁移，RPF1 槽归还与 UART 点云路径独立，并在 `mss_main.c` 的 DPM 结果通知处分流至网络队列。模式 0 沿用 SDK 的结果通知与导出确认。
5. **J9 TCP。** `mss_main.c` 沿用 `mss_enet.syscfg` 和 `ti/demo/utils/enet_stream.c`、`enet_cpswconfighandler.c` 的 CPSW、PHY、IP 初始化。改接 `enet_tcpclient.c` 的连接任务，使 EVM 主动连接主机 RPF1 TCP 监听。可沿用 `enetStreamCfg` 配远端 IP，RPF1 端口单独配置且默认 `9100`。在 RPF1 连接上仅发送 RPF1 批次。主机在可达的局域网地址绑定监听，配置与板端一致。每批最多 8 条，等待最旧采集到满 20 ms 则冲刷不足 8 条的批次。网络任务独占分批、编码和连接，低于雷达处理任务的调度优先级。`netconn_write_partly` 用 `NETCONN_COPY | NETCONN_DONTBLOCK` 及待发送偏移处理背压和短写。网络任务需在有连接或重试时至少按批等待粒度调度，建议联调从 1 ms 唤醒上限开始测量。超时 100 ms 或遇到不可恢复错误时关闭连接，丢弃在途与待发批次，重新连接后从新头开始。持续记录采集、入队、过期/满槽、提交给 lwIP、重连与主机收到的批次/剖面数。

## 速率与内存预算

512 格每条为 `24 + 512 × 2 = 1048 B`。单算记录，400–800 条/s 约 3.35–6.71 Mbps。8 条合批时每批 `16 + 8 × 1048 = 8400 B`，应用 TCP 载荷约 **3.36–6.72 Mbps**。假设以太网 MTU 1500、IPv4/TCP 无选项、无 VLAN，每批至少 6 个数据段。按每段 78 B 的 IP/TCP 和链路开销计，顺向约 3.55–7.09 Mbps，另留 ACK、重传和调度余量。TI EVM 指南 §2.4.5 说明 J9 经 DP83867 与默认连到 J9 的 RGMII，并给出 10/100 Mbps 的接口基线。H3 记录实际协商速率及双工，预算按 100 Mbps 对照。 [TI EVM 用户指南](https://www.ti.com/lit/ug/spruj22c/spruj22c.pdf)

| 区域 | 512 格预算 |
| --- | --- |
| 共享 L3 导出 | 每槽 `1024 B` 格数据 + 预留 `32 B` 描述符，按 128 B 对齐预留 `1152 B`，双槽 `2304 B`。 |
| MSS L3 编码 | 8 条 staging `8192 B` + 单在途报文 `8400 B`，报文按 128 B 对齐预留 `8448 B`，共 `16640 B`。与共享 L3 合计 `18944 B`，约 18.5 KiB。 |
| 数据通路工作区 | 512 格 × 4RX × 4 B 共 `8192 B`/chirp。模式 2 的 8 chirps 原始复数立方体共 `65536 B`，按 SDK 实际重用的 L3 区核算。参考投影依次处理单个频格，复数切片另需最多 `8192 B`，每格 8 B 峰值数组共 `4096 B`，可置 DSS 本地 RAM 或 L3。具体 FFT 临时区由短 FFT 实现和链接映射核验。 |
| MSS TCM | 32 位指针且 8 字节对齐的目标 ABI 下，8 个 `Rpf1Sample` 约 `256 B`。连同模式、计数器及 RTI 状态预留 `1 KiB`，任务栈另按链接映射与栈水位核验。DMA 或跨核共享缓冲区放 L3。 |

以上为设计预算，L3 还需保留 SDK 本身的雷达缓冲和 lwIP TCP 发送窗口、pbuf、CPSW/EDMA 描述符。编码器协议允许 2048 格、16 条/批，MSS 原型固定最多 512 格、8 条/批。4RX 合成乘加、Q9 数学库和软件 CRC32 的耗时应计入 H3 测量。核验 `T_RF + T_关键路径` 及跨帧可重叠区间，分别检查 400、800 条/s 下的最大积压、超期和序号缺口。

## RPF1 线缆合同

与 [profile_stream.py](../../profile_stream.py) 一致，批次按 TCP 字节流拼接。`HEADER = <4sBBHII` 为 16 字节，以批次开头为偏移 0。所有多字节字段采用小端，紧密排列。

| 字节偏移 | 字段 | 格式 | 说明 |
| ---: | --- | --- | --- |
| 0 | `magic` | `4s` | `MAGIC = b"RPF1"`，十六进制 `52 50 46 31`。 |
| 4 | `version` | `B` | `VERSION = 1`。 |
| 5 | `reserved` | `B` | 必须为 0。 |
| 6 | `count` | `H` | 批内记录数，1–16。 |
| 8 | `body_bytes` | `I` | 仅 body 的字节数，等于记录头与距离格载荷的总长度。 |
| 12 | `body_crc32` | `I` | 仅 body 的 CRC32。 |

`RECORD = <QQiBBH` 为 24 字节，以下偏移以每条记录开头为 0。每个记录头紧跟本条距离格，下条记录紧接上条最后一格。

| 字节偏移 | 字段 | 格式 | 说明 |
| ---: | --- | --- | --- |
| 0 | `sequence` | `Q` | 无符号 64 位采集序号。 |
| 8 | `acquisition_ns` | `Q` | 无符号 64 位采集纳秒时标。 |
| 16 | `yaw_millideg` | `i` | 有符号 32 位毫度。未知为 `-1`（`ff ff ff ff`），Python 解码为 `None`。 |
| 20 | `angle_source` | `B` | `SOURCE_UNKNOWN = 0`、`ANGLE_ENCODER = 1`、`ANGLE_SYNTHETIC = 2`。已知角度范围 `0 ≤ yaw_millideg < 360000`。 |
| 21 | `time_source` | `B` | `SOURCE_UNKNOWN = 0`（时标须为 0）、`TIME_DEVICE_MONOTONIC = 1`、`TIME_SYNTHETIC_SHARED_HOST = 2`。 |
| 22 | `bin_count` | `H` | 距离格数，1–2048。 |
| 24 | `bins_u16le` | `H[]` | `bin_count` 个无符号 16 位 Q9 值，无填充。 |

`MAX_BINS = 2048`，`MAX_BATCH_SAMPLES = 16`，`MAX_PACKET_BYTES = 65936`（含头），`MAX_FEED_BYTES = 263744`（主机单次 `feed()` 上限，发送端按 TCP 字节流发送）。CRC 使用 IEEE 802.3 CRC32 的反射多项式 `0xEDB88320`，初值与输出异或均为 `0xFFFFFFFF`。取 CRC 的输入从批偏移 16 开始，包含全部记录头和距离格，批头不计入。无效批次依照主机合同终止本连接的解码，重连使用新解码器。

### 黄金报文

下列 72 字节由 `profile_stream.encode_batch()` 生成。记录 1 的序号为 `0x0102030405060708`，时标为 `0x1112131415161718`，角度未知，距离格为 `[0, 0x1234, 65535]`。记录 2 的序号和时标各加一，编码器角度为 `359999` 毫度，距离格为 `[512]`。两条 `time_source` 均为 1。body 长度为 56 字节，黄金 CRC32 `0xA870E656`。

```rpf1-hex
52 50 46 31 01 00 02 00 38 00 00 00 56 e6 70 a8
08 07 06 05 04 03 02 01 18 17 16 15 14 13 12 11
ff ff ff ff 00 01 03 00 00 00 34 12 ff ff 09 07
06 05 04 03 02 01 19 17 16 15 14 13 12 11 3f 7e
05 00 01 01 01 00 00 02
```

H3 先用板端 `rpf1_encode_batch()` 生成该向量并逐字节比对。随后在模式 0 核对 UART 基线，在模式 1/2 用受控输入核对 4RX IQ 通道、距离格映射及 Q9，连续抓取目标速率数据并检查链路背压、断开重连、RTI 回绕单调性和采集事件偏差。设备单调时标的 RF 相关延迟和主机时钟映射需要实测后方可用于现场方位配准。
