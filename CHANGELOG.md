# Changelog

本文件记录 `codex/radar-camera-web-fusion` 分支上的主要版本里程碑与验证边界。格式参考 [Keep a Changelog](https://keepachangelog.com/)。

## [Unreleased]

### Added

- **P4.3（`26e2829`）** 新增 AWR2944P 轻帧 1D Range FFT、短 Doppler 最大能量投影、4RX Q15 相干合成及 J9 RPF1 固件规格和参考 C 草案。21 项指定离线回归通过，72 字节黄金报文及 CRC32 与 Python 合同一致。板端交叉编译、烧录与实机测试待 H3。
- **P4.2（`f7eab2e`）** 新增默认关闭的外部 IMU/GNSS 航向补偿，使用同一主机时基上的短弧插值，航向缺测或质量超限时拒绝帧，时间倒退时重置滚动地图。在线和回放相机投影支持确认米制强度航迹，共享坐标变换并沿用点云门控。指定 97 项离线回归全部通过，实机航向与现场投影精度待核验。
- **P4.1（`b902dfc`）** 雷达数据源新增可显式启用的 TCP RPF1 监听与主动连接，默认保留串口 TLV。TCP 批次经统一发布路径进入实时配准，坏包断连后可恢复。`127.0.0.1` 回环实测 596.5 条/s，480 条 512 格剖面全部配准且紧凑增量逐格一致，解码错误为 0。J9 实机链路待现场验证。
- **P3.1（`303ea5f`）** 新增 77 GHz PTFE 双曲面柱面透镜和 ±5 mm 调焦卡座生成器，支持导出二进制 STL、预览和确定性 JSON。在三个调焦位置完成两方案的锁紧雷达罩 360° 扫掠验算，最小径向间隙分别为 47.155 mm 和 7.682 mm。9 项离线测试通过。
- **P2.4（`610e1eb`）** 新增离线 1 rpm 方向图分析工具，支持从完整圈或局部扇区的已配准 TLV2 提取双程波束宽度、主瓣偏差和旁瓣电平，按 TX 与 RX 对称假设折算单程指标，并导出 P2.2 可直接读取的归一化 PSF。方向图与 DSP 各 11 项离线回归通过，合成 Q9 录制的转速估算为 1.000 rpm。
- **P2.3（`e01f8b7`）** 实时与历史 TLV2 强度 PPI 新增默认关闭的目标跟踪叠层，显示确认航迹的扇形框、ID、距离、SCR 和尾迹。Python 与网页支持跨北向聚类、方位缺口断开、Kalman 全局关联和 3／5 起批。跟踪使用新采样，显示重绘复用航迹。离线回归通过跟踪 7 项、DSP 11 项和网页 87 项。
- **P2.2（`0a085a6`）** 实时与历史 TLV2 强度 PPI 新增固定相对 Q9 dB 窗和可选 OS-CFAR 检出叠加，近门限为黄、强检出为红。盲区与未采样方位继续留白，原始剖面保持完整。新增 Python 跨圈平滑与实验性 Richardson–Lucy 方位锐化。离线验收通过 DSP 11 项、网页全量 84 项，锐化使用合成 PSF。
- **P1.4（`cc30dba`）** QD4310 新增按转速调节周期的可选格点轮询，默认保留固定等待。实时配准可使用 RF 延迟补偿和设备周期回归时基。新增只读 CW/CCW 延迟与零偏拟合工具，使用同一 CFG 的双向录制并报告各圈峰值残差。功能已通过模拟串口和合成录制回归，RF 时延及零偏待现场标定。
- **P1.3（`8190e89`）** 新增三套 100 Hz 理论候选 CFG 和实时物理参数卡片。表单同步更新 ADC 采样点和 TDM chirp，网页下发遇到占空比、UART、ADC 或 chirp 冲突时默认阻断，核对后可显式启用覆盖并确认。三套预设已通过离线计算及浏览器回归，待实机核验。

### Fixed

- **P1.0（`ddee649`）** Windows 上的主机剖面流基准通过系统版本和处理器环境变量生成机器元数据，避开 WMI 查询。
- **P1.2（`d46f8b0`）** CFG 命令收到 `Error` 或连续 5 条无响应时停止下发，将失败原因显示在网页，并保留上次成功的活动配置。串口在发布前校验 TLV 边界和载荷对齐，记录并丢弃坏包，从坏包帧头后重新同步，避免吞掉后续完整帧。

### Changed

- **P2.1（`95977d2`）** 实时和历史强度 PPI 使用极坐标像素查表与离屏 `ImageData` 绘制，保留未采样方位透明、盲区、组内峰值和回放缺口点击。WebSocket 增量改用 `u16le_b64_v1`，网页同时接受传统数组。单条 512 格合成剖面的增量 JSON 减少 53.7%，五组离线回归共 187 项通过。
- **P1.1（`4915b61`）** 实时扫描和浏览器 PPI 将缓存上限提高到 1024 条，历史回放窗口允许最多 1024 条索引记录。

### Planned

后续规划（待依次开展与验证）：

- **Phase 2（极坐标高速渲染与 2D 检测跟踪）** 采集现场 1 rpm 角反录制，核验实测方向图及其 PSF 的方位锐化效果。
- **Phase 3（结构光学辅助）** 补充透镜 STEP 导出，并现场核验装配、调焦及加／去透镜的方向图。
- **Phase 4（板端固件与 J9 主链）** 在 H3 集成 P4.3 参考补丁，交叉编译与烧录，核验 J9 RPF1 采集时标、吞吐及现场配准。

## [0.2.0-o01-o08-offline] - 2026-11-30

### Added

- **O01 只读采集基线审计**：新增 [tools/audit_scan_capture.py](tools/audit_scan_capture.py)、[test/test_audit_scan_capture.py](test/test_audit_scan_capture.py)、[docs/validation/o01_scan_capture_baseline.md](docs/validation/o01_scan_capture_baseline.md) 与 [docs/validation/capture_20261119_153129_clear_diagnosis.md](docs/validation/capture_20261119_153129_clear_diagnosis.md)，固化 11 月 9 日与 11 月 19 日原始采集包的包头/载荷边界核验与异常偏移定位。
- **O04 显示对照与成对预检**：新增 [tools/compare_tlv2_background.py](tools/compare_tlv2_background.py)、[tools/compare_tlv2_background.js](tools/compare_tlv2_background.js)、[tools/preflight_tlv2_pair.py](tools/preflight_tlv2_pair.py) 及对应单元测试与文档 [docs/validation/o04_tlv2_background_comparison.md](docs/validation/o04_tlv2_background_comparison.md)。
- **O05 编码器轮询调度与仿真**：新增 [tools/simulate_encoder_polling.py](tools/simulate_encoder_polling.py)、[test/test_encoder_poll_simulation.py](test/test_encoder_poll_simulation.py) 与 [docs/validation/o05_encoder_poll_simulation.md](docs/validation/o05_encoder_poll_simulation.md)，覆盖 30/60/90/120 rpm 与 USB 顺畅/抖动/掉线 24 组条件仿真。
- **O06 CFG 解析与距离轴工具**：新增 [docs/AWR2944P_当前CFG参数与理论性能解析_2026-11-03.md](docs/AWR2944P_当前CFG参数与理论性能解析_2026-11-03.md)、[tools/build_cfg_report_docx.js](tools/build_cfg_report_docx.js) 与 [docs/validation/o06_cfg_and_ppi_range.md](docs/validation/o06_cfg_and_ppi_range.md)。
- **O07 主机剖面协议 `RPF1`**：新增 [profile_stream.py](profile_stream.py)、[tools/benchmark_profile_stream.py](tools/benchmark_profile_stream.py)、[test/test_profile_stream.py](test/test_profile_stream.py) 与 [docs/validation/o07_host_profile_stream.md](docs/validation/o07_host_profile_stream.md)，支持小端定长批次封包、CRC32 校验与 100/800 条/s 本机回环压测。
- **O08 雷达与相机离线回放及验收索引**：新增 [tools/fusion/radar_camera_replay.py](tools/fusion/radar_camera_replay.py)、[tools/fusion/radar_camera_replay.html](tools/fusion/radar_camera_replay.html)、[test/test_radar_camera_replay.py](test/test_radar_camera_replay.py)、[docs/validation/o08_radar_camera_replay.md](docs/validation/o08_radar_camera_replay.md) 与总验收索引 [docs/validation/mas10_offline_checklist_audit.md](docs/validation/mas10_offline_checklist_audit.md)。
- **硬件雷达罩参数化脚本**：新增 [hardware/radome/generate_radome.py](hardware/radome/generate_radome.py) 与几何验证报告 [hardware/radome/geometry_report.json](hardware/radome/geometry_report.json)（`.stl` 与预览 `.png` 不入库）。
- **版本与多工作树治理文档**：新增 [docs/BRANCH_BASELINE.md](docs/BRANCH_BASELINE.md) 与本文件。

### Changed

- **O02/O03 历史 TLV2 回放与缺口定位**：更新 [radar_replay.py](radar_replay.py)、[radar_app.html](radar_app.html)、[radar_server.py](radar_server.py)、[tools/register_scan_capture.py](tools/register_scan_capture.py)、[tools/replay_scan_timebases.py](tools/replay_scan_timebases.py) 及 [test/test_radar_replay.py](test/test_radar_replay.py)、[test/test_radar_app.py](test/test_radar_app.py)，实现原始 TLV2 强度历史回放、滚动最近 360° 与固定零位分圈切换、PPI 暗区与最大角间隔点击溯源（[docs/validation/o02_historical_tlv2_replay.md](docs/validation/o02_historical_tlv2_replay.md)、[docs/validation/o03_historical_ppi_gap_evidence.md](docs/validation/o03_historical_ppi_gap_evidence.md)）。
- **编码器格点决策与距离轴核验**：在 [qd4310_motor.py](qd4310_motor.py) 提炼纯函数 `next_status_poll()`（在线默认轮询节奏暂未切换），扩展 [tools/offline_range_axis.py](tools/offline_range_axis.py) 与 [test/test_offline_range_axis.py](test/test_offline_range_axis.py)。
- **仓库忽略规则与分支清理**：更新 [.gitignore](.gitignore) 以排除实录数据（`docs/linux/`、`记录/`）、可复现离线验证产物（`docs/validation/artifacts/`、`docs/*.docx`）及硬件二进制模型/图片；删除 5 个与同名基线 SHA 完全一致的本地 `*.sync-conflict-20261026-*` 冗余分支。

### Verification

- **全量单元测试**（提交前在同一份工作树代码运行）：
  - 命令：`.venv\Scripts\python.exe -B -m unittest discover -s test`
  - 结果：共运行 452 项，450 项通过，2 项因 Windows 缺少符号链接权限跳过，0 失败。
- **阶段提交记录**：
  - `f594935`：`chore(git): ignore capture data, recordings, validation artifacts, and generated hardware binaries`
  - `41b7038`：`feat(offline): add O01-O06 capture audit, TLV2 replay, gap evidence, and polling simulation`
  - `3a889e6`：`feat(stream): add O07 RPF1 profile protocol, O08 radar-camera replay, and audit index`
  - `7bde928`：`feat(hardware): add parametric 77GHz radome v2 generator and geometry report`

### Known Limits

- 当前结果均为离线回放、虚拟时钟仿真与 `127.0.0.1` 回环压测，**不代表**树莓派实机、J9 以太网接口、板端独立剖面输出率、RF 采集时标校准、高速机械稳定性或水面 200 m 实测通过。
- O04 仍缺少通过 `tools.preflight_tlv2_pair` 校验的同设置、共同扇区带方位空场/角反成对实录；O08 使用录制器生成的合成时钟夹具完成验证，仓库内暂未归档实机同步相机会话。
- O05 的 `next_status_poll()` 尚未接入在线 `qd4310_scan_loop`；[radar_server.py](radar_server.py) 的 CFG 下发错误返回与串口 TLV 长度严格丢弃逻辑尚待 Phase 1 改造。
- 当前提交与标签 `v0.2.0-o01-o08-offline` 仅保存在本地仓库，尚未 `git push` 到远端。
