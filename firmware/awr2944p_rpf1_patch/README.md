# AWR2944P RPF1 参考 C 补丁

本目录是面向 TI `mmwave_mcuplus_sdk` mmw_demo 的参考源码。[固件规格](../../docs/plans/awr2944p_1d_fft_j9_rpf1_firmware_spec.md)给出采集模式、时标、内存预算和黄金报文。本轮未在 Windows 宿主机交叉编译、烧录或实测 J9。

| 文件 | 用途 |
| --- | --- |
| `rpf1_wire.h` / `rpf1_wire.c` | C99 线缆常量、样本校验、小端批次编码和 CRC32。 |
| `range_1d_coherent.h` / `range_1d_coherent.c` | 4RX 复数 Q15 校准合成、逐 Doppler 格更新峰值能量以及 Q9 幅值量化。 |
| `mmw_demo_j9_rpf1_hook.c` | R5F/MSS CLI 模式解析、RTI tick 换算、分批与 lwIP 非阻塞发送钩子。 |

## 集成步骤

1. 以 SDK 04.07.02.01 的 `ti/demo/awr2x44P/mmw_tdm` 为起点。配齐规格中的 MCU+ SDK、DFP、TI Arm LLVM 4.0.2.LTS、C66x 8.3.13、DSP 库、GNU Make、CCS 工具和 SysConfig 1.23.0。按安装目录配置 `scripts/windows/setenv.bat`。用 `gmake mmwDemoTDMEnet` 在该目录构建原版参考映像，保存链接映射与可回退镜像。
2. 将 `range_1d_coherent.c` 加入 DSS 目标，连接到 Range FFT 后的 DPC 分支。启用 C99、双精度和对应数学库。在 `dss_main.c` 补齐 Q9 共享 L3 双槽、DPM/IPC 槽号发布、缓存维护与接收确认。集成时从 TI 复数布局显式取实部与虚部，按逻辑 RX 顺序传给访问函数。轻帧用一个复数切片，兼容模式为每个短 Doppler 频格更新同一清零的峰值数组。
3. 将 `rpf1_wire.c` 和 `mmw_demo_j9_rpf1_hook.c` 加入 MSS 目标，把钩子函数声明放入该 SDK 工程的 MSS 内部头文件。仅对 ENET 目标定义 `RPF1_WITH_LWIP`。链接脚本把 `.rpf1_l3` 放入与雷达 cube 不重叠的 MSS L3 区域，核对 128 B 对齐。`mmw_cli.c` 包装 `rpf1_stream_cfg()`，解析成功才应用配置。MSS 默认模式 `0`，保留原 UART TLV。模式 `1` 和 `2` 分别为轻帧和短 Doppler 投影，停止状态下设置。
4. 用 `mss_main.c` 的 RTI 适配层锁存原生采集 tick，扩展计数器后调用 `rpf1_rti_ticks_to_ns()`。按序号和帧标识与 DSS 结果配对。网络任务处理配对完成的槽时调用 `rpf1_stream_push()`，返回后即可释放槽。原型容量为 512 格和 8 条/批。采集回调只发布描述符，连续累积的序号用于检查跨槽丢失。
5. 在 ENET worker 中复用 `enet_tcpclient.c` 的连接建立流程，端口使用 RPF1 的 `9100`，按实际设定配置主机监听。连接工作线程独占全部 `rpf1_stream_push()`、`rpf1_stream_poll()` 与 `rpf1_stream_disconnect()` 调用。定时调用 `rpf1_stream_poll(conn, now_ns)`，短写由待发送偏移继续处理。返回 `-1` 时关闭旧连接、清空批状态，再退避重连。在无连接期间回收采集槽并单独计数。连接或断开均按完整批次边界重置编解码。模式切换或 `sensorStop` 后，退队并关闭旧连接后调用 `rpf1_stream_disconnect()`。`rpf1_stream_dropped_profiles()` 只记录本钩子丢弃的剖面。
6. 在 H3 重建 SDK 目标，检查 MSS/DSS `.map`、生成 `.appimage` 或板卡匹配的 `.appimage.hs`，按 H3 流程烧录。先比较固件编码输出与规格里的 72 字节黄金报文，再核验 UART 模式 0、两种采集模式、J9 吞吐、时标和丢剖面计数。

合同测试通过 Python 编解码器验证黄金报文、破坏 CRC 的拒绝行为，并检查 C 源文件和规格。板端 C 执行结果、真实短写行为和 FFT 时限由 H3 记录。
