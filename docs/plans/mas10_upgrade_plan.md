# MAS10 对标升级开发计划与 Codex 任务清单

## 1. 基线与开发纪律

- **目标工作树**：`D:\hp-laptop\USV\awr2944_radar_camera_web_fusion`
- **主开发分支**：`codex/radar-camera-web-fusion`
- **起点基线**：标签 `v0.2.0-o01-o08-offline`（`b2b37c0`，详见 [BRANCH_BASELINE.md](../BRANCH_BASELINE.md) 与 [CHANGELOG.md](../../CHANGELOG.md)）
- **调度模式**：由编排线程按阶段委派 Codex（`gpt-6.2-sol`，`reasoningEffort: "high"`）逐项小闭环实施；严禁修改其余 3 个 worktree，严禁未经确认 `git push`，严禁任何启用电机/下发串口命令等硬件动作。
- **验收与记录规则**：
  1. 严格遵循 TDD：**先写或更新失败测试 → 最小改动实现 → 运行聚焦测试与相关回归测试 → 单项/小闭环独立提交**。
  2. 每次 `git commit` 前必须检查 `git diff --cached --name-only`，确保不将 `docs/linux/`、`记录/`、`docs/validation/artifacts/`、`*.docx`、`*.stl`、`*.step`、`*.png` 等二进制或生成产物入库。
  3. 每项提交完成后，在本文件中将对应条目标记为 `[x]` 并写明提交短 SHA，同时更新 `CHANGELOG.md` 的 `[Unreleased]`（或里程碑小节）。

---

## 2. Phase 1：200 Hz / 404 线可靠性补丁与波形护栏（纯软件，优先执行）

- [x] **P1.0 修复 Windows Python 3.12 WMI 测试阻塞**（`ddee649`）
  - **目标文件**：`tools/benchmark_profile_stream.py`（第 185 行）、`test/test_profile_stream.py`
  - **实施内容**：将 `run_benchmark()` 中对 `platform.platform()` / `platform.processor()` 的直接调用替换为非 WMI 安全辅助函数 `_machine_metadata()`（Windows 下使用 `sys.platform`、`sys.getwindowsversion()` 与 `os.environ.get("PROCESSOR_IDENTIFIER") or os.environ.get("PROCESSOR_ARCHITECTURE", "")` 组装平台与处理器描述，非 Windows 保留 `platform.platform()` / `platform.processor()`），保持返回结构 `machine` 字段键不变。在 `test/test_profile_stream.py` 增补回归单测，验证 Windows 路径不触发 `platform._wmi_query` / `platform.platform` 且 `LoopbackPressureTests` 稳定快速通过。
  - **验收命令**：`.venv\Scripts\python.exe -B -m unittest discover -s test -p test_profile_stream.py -v`

- [x] **P1.1 提升极坐标剖面缓冲上限（512 → 1024 方位线）**（`4915b61`）
  - **目标文件**：`live_scan.py`（第 37、39 行）、`radar_replay.py`（第 21 行）、`radar_app.html`（第 3724–3725、4732 行）、`test/test_live_scan.py`、`test/test_radar_replay.py`、`test/test_radar_app.py`
  - **实施内容**：将 `LiveScanAssembler` 默认 `max_map_frames` 与 `max_profile_spokes` 由 `512` 提升至 `1024`（保留正整数校验与有界淘汰机制）；将 `radar_replay.py` 的 `HISTORICAL_WINDOW_RECORDS` 由 `512` 提升至 `1024`；同步更新 `radar_app.html` 前端 `intensityPpiState.spokes` 上限至 `1024` 及历史提示文案“最多绘制 1024 条索引记录”。核查并更新相关测试，新增覆盖 600–1024 方位线完整保留、超出 1024 正常淘汰及容量截断诊断的用例（显式传入自定义小容量的原有测试保持不变）。
  - **验收命令**：
    - `.venv\Scripts\python.exe -B -m unittest discover -s test -p test_live_scan.py -v`
    - `.venv\Scripts\python.exe -B -m unittest discover -s test -p test_radar_replay.py -v`
    - `.venv\Scripts\python.exe -B -m unittest discover -s test -p test_radar_app.py -v`

- [x] **P1.2 串口坏包严检与 CFG 下发 `Error` 阻断**（`d46f8b0`）
  - **目标文件**：`radar_server.py`、`radar_control.py`、`radar_health.py`、`radar_app.html` 及对应测试
  - **实施内容**：
    1. 逐条校验 CFG 的 CLI 回显。收到 `Error` 或连续 5 条命令无响应时停止下发、关闭配置串口，并将失败行和原因送到网页。服务端保留上次成功的 `active_config`。
    2. 发布串口帧前校验包头、TLV 头和载荷边界以及 TLV1/2/7 的元素宽度，兼容 TI 填充。坏包增加 `malformed_packets` 计数并跳过 8 字节帧头魔数，继续寻找有效帧。模拟串口验证了丢弃 `#38314` 后恢复 `#38315`。
  - **离线验收**：串口、CFG 控制和健康状态测试及审计、回放和配置相关浏览器回归共 44 项通过。全量回归使用测试进程内的 Windows 版本查询回退，共 465 项，463 项通过，2 项因 Windows 缺少符号链接权限跳过。

- [x] **P1.3 预设 CFG 固化 + 表单联动修复 + 实时物理参数计算器与下发护栏**（`8190e89`）
  - `cfg_physics.py` 与网页使用同一套理论计算口径。占空比超过 50%、UART 预估占用超过 80%、ADC 采样超出斜坡、两处采样点不一致，以及有效 chirp 缺项或 TX 位超出掩码，均会在网页标红并默认阻断下发。核对问题后可显式启用覆盖，再执行确认。
  - 表单修改 ADC 采样点时同步更新 `profileCfg` 和 `frameCfg`。表单切换 TX 数时重建 TDM chirp 并更新帧索引，原始编辑器可继续保留手写同发配置。
  - 三套预设均通过理论护栏。靠泊、精细、避障预设的 512 格末格分别为 37.40 m、103.89 m、249.34 m，占空比分别为 21.44%、18.88%、18.88%。UART 以每帧 32 点估算均为 56.32%，模型涵盖帧头、距离剖面、stats 和点云。
  - 离线验收共 104 项通过。`test_cfg_physics.py` 6 项，`test_offline_range_axis.py` 13 项，`test_radar_control.py` 6 项，`test_radar_app.py` 79 项。预设的板端运行和现场探测距离仍待实机核验。

- [x] **P1.4 接入 O05 格点轮询 + `rf_latency_s` / `device_time_cpu_cycles` 时基 + CW/CCW 延迟拟合 CLI**（`cc30dba`）
  - QD4310 默认使用 `fixed_wait`。显式配置 `qd4310_poll_policy=deadline` 或设置 `RADAR_QD4310_POLL_POLICY=deadline` 后，方向核验和实时配准按目标转速计算格点周期。状态返回所选策略与累计跳过的格点数。
  - 默认按主机解析时钟配准，`registration_rf_latency_s` 为 0，`registration_rf_time_calibrated` 为 false。`registration_clock_mode` 可显式选择主机解析、CFG 帧计数估计或 32 位设备周期回归。配置延迟后按平移后的时间查找编码器括区。录制、实时状态和 TLV2 方位线携带时基、延迟和标定标志。
  - `tools/calibrate_scan_latency.py` 在每个方向至少使用两圈中各一条有效配准的 TLV2 目标峰值，并核对两份原始 CFG 的 SHA-256。可用 `--bin-range FIRST LAST` 指定包含端点的零基目标距离格，用 `--target-true-yaw-deg` 提供独立测得的方位以计算零偏。
  - 七组指定离线测试分别通过，同进程合跑 125 项通过。合成数据验证了超时跳槽和调速、设备计数回绕与重置、旧括区延迟配准，以及跨零度的 20 ms 延迟拟合和 CFG 不一致拒绝。全量回归使用测试进程内的 Windows 无 WMI 回退，共 495 项，493 项通过，2 项因符号链接权限跳过。实机轮询、RF 时延和机械零偏仍由 H2 现场采集验收。

---

## 3. Phase 2：极坐标高速渲染与 2D 成像/检测/航迹闭环（纯软件）

- [x] **P2.1 极坐标 LUT `ImageData` 渲染器 + 紧凑增量传输**（`95977d2`）
  - 强度 PPI 缓存与画布尺寸对应的像素查表。旋转更新屏幕方位到显示单元的映射，复用像素几何。离屏图层在未采样方位保持透明，保留盲区、实测方位刻度、距离组内的单格峰值和历史缺口点击。
  - WebSocket 的 `intensity_ppi` 增量使用 `u16le_b64_v1`，保留每条方位线的元数据。网页接受紧凑和传统数组两种格式，服务端默认接口继续返回传统数组。单条 512 格合成剖面的增量 JSON 从 4,063 字节降至 1,881 字节，减少 53.7%，解码逐格一致。
  - 使用 `.venv\Scripts\python.exe -B -m unittest discover -s test -p <测试文件> -v` 完成五组离线回归，共 187 项通过。配准 39 项（`test_live_scan.py`），服务端串口和推流 18 项（`test_radar_server_serial.py`），电机协议与服务模式 38 项（`test_qd4310_motor.py`），回放 11 项（`test_radar_replay.py`），网页全量 81 项（`test_radar_app.py`）。
  - 本机无头 Chrome 使用 1024 × 512 像素画布和 1024 条方位线 × 512 格合成输入。首次绘制 19.6 ms，之后 20 次旋转重绘中位数 4.7 ms、最大 8.0 ms，像素查表总共构建 1 次。全部验收使用离线夹具。

- [x] **P2.2 固定 dB 动态范围窗 + 2D 极坐标 OS-CFAR 红绿叠加 + 跨圈平滑 + 实验性方位锐化**（`0a085a6`）
  - **目标文件**：新增 `polar_intensity_dsp.py` 和 `test/test_polar_intensity_dsp.py`，更新 `radar_app.html` 和 `test/test_radar_app.py`。
  - **实施内容**：Python 支持 TI Q9 转相对 dB、固定动态窗、带保护单元的 2D 极坐标 OS-CFAR、按扫描代际重置的跨圈指数平滑，以及读取 PSF JSON 的截断 Richardson–Lucy 方位锐化。实时和历史 TLV2 PPI 新增可选的 35–75 dB 相对窗及红／黄检出叠加，默认使用背景扣除且叠加关闭。检出基于原始距离格，排除盲区且参考窗不跨未采样缺口。网页回归验证了原始剖面引用与样本值不变。
  - **验收命令**：`.venv\Scripts\python.exe -B -m unittest discover -s test -p test_polar_intensity_dsp.py -v` 与 `test_radar_app.py`。
  - **离线验收**：代码提交前，Python 11 项（0.421 秒）和网页全量 84 项（136.080 秒）均通过。浏览器合成输入核对了固定窗亮度独立性、红／黄像素、盲区、透明缺口、历史回放，以及与 Python 的数学一致性。
  - **合成夹具测量**：1024 × 512 网格的 Python OS-CFAR 连跑三次耗时 0.383–0.407 秒。使用合成 PSF 迭代 20 次，双目标谷深从 0.17 dB 提高到 2.30 dB，单目标 3 dB 宽度从 7 格缩到 3 格，恢复前后总功率差在 1.5% 以内。现场 PSF 采集和标定由 P2.4 及后续实测验证。

- [x] **P2.3 强度检出 → 聚类 → 多目标连续跟踪闭环**（`e01f8b7`）
  - 原始距离格的 OS-CFAR 检出经 4／8 连通聚类，支持跨北向并按方位缺口断开。簇输出加权质心、相对信杂比和扇区面积。无距离格宽时沿用 bin，米制距离及面积留空。
  - 笛卡尔常速 Kalman 跟踪使用马氏距离与欧氏距离双门控，先全局分配确认航迹，再分配暂态航迹。默认 3／5 起批，确认航迹最多滑行 4 次有效漏检。实时与历史 TLV2 PPI 可选叠加扇形框、ID、距离、SCR 和尾迹。滚动窗的既有回波可供 CFAR 参考，只有新采样提供命中证据。显示重绘沿用缓存，固定零位圈回放按当前记录索引过滤跟踪输入。
  - 代码提交前，以 `.venv\Scripts\python.exe -B -m unittest discover -s test -p <测试文件> -v` 完成 105 项离线回归。`test_polar_target_tracker.py` 7 项（0.947 秒），`test_polar_intensity_dsp.py` 11 项（0.428 秒），`test_radar_app.py` 87 项（138.929 秒，含原有 84 项）。
  - 固定种子海杂波合成序列中，静止浮标和两个运动目标在第 3 帧起批，交叉和连续两帧遮挡期间保持 ID，消失后第 5 次漏检丢批。单帧孤立杂波未起确认航迹。网页夹具验证了 Python／JS 结果一致、旋转与缩放缓存复用、原始剖面完整、代际清空和回放倒退。水面实测验收待进行。

- [x] **P2.4 1 rpm 方向图实测分析工具**（`610e1eb`）
  - `tools/measure_beam_pattern.py` 从已配准的原始 TLV2 读取固定角反的距离格峰值，支持局部扇区和按序号选取完整圈。报告保留 CFG 哈希、理论距离格宽、配准时基、RF 时延与校准标志，并由配准角度和时间估算转速。
  - 双程宽度使用主瓣两侧首次下穿的观测交点。单程宽度按 TX 与 RX 方向图对称折算。未观测到双程 −12 dB 的双侧交点时，单程 6 dB 宽度留空。CLI 支持 `--bin INDEX` 或 `--bin-range FIRST LAST` 选择零基距离格，以 `--report-out` 和 `--psf-out` 分别保存报告和 P2.2 可直接读取的 PSF JSON。
  - 合成高斯夹具的双程 3 dB、双程 6 dB 和单程 6 dB 宽度分别为 7.071°、10.000° 和 14.142°。`sinc⁴` 夹具的双程及折算单程首旁瓣分别为 −26.523 dB 和 −13.261 dB。164 帧合成 Q9 录制覆盖 48.9°，转速估算为 1.000 rpm，折算单程 3 dB 宽度为 9.999°。
  - P2.2 直接读取合成录制导出的 161 点 PSF。25 次 Richardson–Lucy 迭代后，双目标谷深从 1.32 dB 增至 7.19 dB，单目标 3 dB 宽度从 6.9° 缩至 2.7°。现场角反方向图和 RF 时基标定待实测。
  - 使用 `.venv\Scripts\python.exe -B -m unittest discover -s test -p <测试文件> -v` 完成离线验收。`test_measure_beam_pattern.py` 和 `test_polar_intensity_dsp.py` 各通过 11 项。

---

## 4. Phase 3：77 GHz PTFE 柱面透镜参数化设计脚本（与软件并行）

- [x] **P3.1 77 GHz PTFE 双曲面柱面透镜与可调焦卡座生成器**（`303ea5f`）
  - **目标文件**：新增 `hardware/lens/generate_ptfe_lens.py`、`hardware/lens/geometry_report.json`、新增 `test/test_ptfe_lens_geometry.py`、更新 `.gitignore`（追加忽略 `hardware/**/*.step`）
  - **实施内容**：仿照 `hardware/radome/generate_radome.py` 实现方案 A（保持 90° 滚转、竖直压缩 `±30°→±8°`，`D=32 mm, f=26 mm`）与方案 B（0° 正装、水平压缩 `±30°→~3.2°`，`D=80 mm, f=60 mm, n=1.442`）双曲面平凸透镜与 ±5 mm 调焦滑槽卡座脚本；核验网格封闭性与现有雷达罩内径 `210 mm` 旋转零干涉。仓库仅追踪 `.py`、`.json` 与测试，不提交 `.stl`/`.step`/`.png`。
  - **验收命令**：`.venv\Scripts\python.exe -B -m unittest discover -s test -p test_ptfe_lens_geometry.py -v`。
  - 离线验收通过 9 项。两方案各以全口径 801 条子午面光线验证，等光程误差与出射角偏差均小于 `1e-12`（分别以 mm 和 rad 计）。按余弦加权口径估计，A、B 的 3 dB 全宽为 8.296°、3.316°，解析捕获半角为 25.152°、26.252°。
  - 4 个网格均封闭、体积为正，且适配 256 mm 打印包络。两个卡座各有 2 条 M3 贯通滑槽，有效行程至少 10 mm。按 `−5 / 0 / +5 mm` 顺序，A 的 360° 最小径向间隙为 `53.516 / 50.472 / 47.155 mm`，B 为 `16.486 / 12.114 / 7.682 mm`。B 的最大扫掠半径为 97.318 mm。
  - 锁紧罩体源代码的内壁转锥高度为 153.6 mm，验算采用该内壁。157.7 mm 是洁净 RF 窗口标注上界及外壁转锥高度。A、B 的最高点分别为 114.0、130.0 mm。装配公差、装入口止退和加／去透镜方向图归 H2 现场核验。

---

## 5. Phase 4：J9 以太网 `RPF1` 在线接入 + 船体运动补偿 + 板端 1D FFT 固件规格

- [x] **P4.1 数据源抽象与 `TcpRpf1Source` 在线接入**（`b902dfc`）
  - **目标文件**：`radar_server.py`、`profile_stream.py`、`radar_health.py`、`test/test_tcp_rpf1_source.py`。
  - **实施内容**：`SerialTlvSource` 和 `TcpRpf1Source` 共享帧发布路径。默认使用串口 TLV。显式传入 `--data-source tcp-rpf1` 后默认监听 `127.0.0.1:9100`，可用 `--rpf1-host`、`--rpf1-port` 和 `--rpf1-mode connect` 改为主动连接。实时配准由独立的编码器样本提供方位，RPF1 方位保留为原始元数据。
  - **软件验收**：向 `127.0.0.1` 按 600 条/s 的目标速率发送 480 条、每条 512 格的剖面。指定回归中从发送开始到末条完成在线配准耗时 0.805 s，实测 596.5 条/s。480 条全部配准，紧凑增量解码后逐格一致，接收丢帧、配准拒绝及解码错误均为 0，健康状态为 `streaming` / `tcp_rpf1`。CRC、魔数和长度错误触发计数与断连，新连接恢复成功。
  - **回归命令**：使用 `.venv\Scripts\python.exe -B -m unittest discover -s test -p <文件名> -v` 分别运行 `test_tcp_rpf1_source.py`、`test_profile_stream.py`、`test_radar_server_serial.py`、`test_radar_health.py`、`test_live_scan.py`，共 76 项通过。全量 553 项中 551 项通过，2 项因 Windows 符号链接权限跳过，耗时 160.941 s。
  - **硬件验收**：本次使用本机 TCP 回环、模拟串口和模拟编码器。J9 实机链路及板端采集时标待现场验证。

- [x] **P4.2 IMU/GNSS 航向去畸变与强度航迹相机投影**（`f7eab2e`）
  - **航向补偿**：`registration_heading_compensation_enabled` 默认关闭。启用后，外部源通过 `add_live_heading_sample()` 提交同一主机单调时钟上的样本。配准时采用最短弧括区插值，默认样本最大间隔 `0.2 s`、最大单步 `45°`。缺测、过期、超限拒绝该帧，时间倒退清空滚动地图。配准事件、TLV2 spoke 和快照报告转台方位、船体航向及补偿状态。
  - **相机投影**：`camera_projection_metadata()` 与离线回放共享强度航迹坐标变换，沿用各自点云的标定、同步、尺寸及固定相机姿态门控。确认米制航迹采用 `z = 0 m` 的水平面假设。固定相机使用船体系航迹，随动相机还需逆转台姿态。世界系航迹须由生产端提供当前帧对齐的 `heading_deg`。如提供 `heading_status`，须为 `fresh`。回放报告新增 `projected_tracks`。
  - **软件实测**：合成 `359° → 1°` 样本的中点为 `0°`。模拟船体转向时，两帧独立配准的静止目标世界方位均为 `30°`。离线相机夹具中，固定和随动相机的确认航迹分别落在 `(22, 24)` 与 `(42, 24)` 像素，深度均为 `4 m`。标定、同步、尺寸或姿态门控拒绝时，相关航迹投影为空。
  - **回归命令**：使用 `.venv\Scripts\python.exe -B -m unittest discover -s test -p <文件名> -v` 分别运行 `test_scan_registration.py`、`test_live_scan.py`、`test_radar_camera_replay.py`、`test_radar_camera_projection.py`、`test_sensor_pose.py`、`test_polar_target_tracker.py`、`test_radar_server_serial.py`，共 97 项通过。全量 562 项中 560 项通过，2 项因 Windows 符号链接权限跳过，耗时 194.010 s。
  - **硬件验收**：真实 IMU/GNSS 数据接入、航向时标与现场相机投影精度待实机核验。

- [x] **P4.3 AWR2944P 板端 1D Range FFT + 4RX 相干合成 + J9 `RPF1` 固件规格与 C 补丁草案（`26e2829`）**
  - [固件规格](awr2944p_1d_fft_j9_rpf1_firmware_spec.md)与[参考 C 源码](../../firmware/awr2944p_rpf1_patch/README.md)覆盖 TI mmw_demo 的轻帧和短 Doppler 投影、4RX Q15 复权值与 Q9 量化、RTI 时标、L3 乒乓和 J9 TCP。设计目标为 400–800 条/s。
  - 使用 `.venv\Scripts\python.exe -B -m unittest discover -s test -p <文件名> -v` 分别运行 `test_rpf1_firmware_contract.py`、`test_profile_stream.py`、`test_tcp_rpf1_source.py`，共 21 项通过。72 字节黄金报文与 Python 编码逐字节一致，CRC32 为 `0xA870E656`，单比特翻转被拒绝。主机回环收到 480／480 条 512 格剖面，解析错误为 0。全量离线回归共 567 项，565 项通过、2 项跳过，耗时 161.793 s。
  - 交叉编译、烧录、板端 C 编码及 J9 吞吐与采集时标实测均归入 H3。

---

## 6. 硬件验收门（自动开发禁止伪造；所有纯软件项 `[x]` 后暂停定时任务并汇总现场核验清单）

- [ ] **H1 O04 成对实录闭环**：同设置、同扇区、带可靠方位的有角反/无角反成对录制（通过 `tools.preflight_tlv2_pair`）。
- [ ] **H2 CW/CCW 延迟与透镜/TX 方向图实测**：CW/CCW 30 rpm 双向扫描标定 `rf_latency_s`；`txMask = 1 / 13 / 15` 与加/去透镜 1 rpm 方向图实测；`rf_test_coupons.stl` 雷达罩透波衰减实测。
- [ ] **H3 200 Hz 串口/J9 实机极限压力与水上 200 m 实测**：交叉编译并烧录 P4.3 草案集成固件，逐字节核验板端黄金报文，验证 J9 在 400–800 条/s 目标下的吞吐、序号连续性和采集时标。验证实机点云并发带宽、高速机械稳定性与实际水面浮标/小艇 `P_D`/`P_FA` 统计。
