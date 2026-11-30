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

- [ ] **P1.2 串口坏包严检与 CFG 下发 `Error` 阻断**
  - **目标文件**：`radar_server.py`（第 1201–1221 行、第 1292–1334 行）、`radar_health.py`、新增或扩展单元测试（如 `test/test_radar_server_parsing.py`）
  - **实施内容**：
    1. 从 `send_config_to_radar()` 提炼纯可测的 CLI 响应校验辅助函数：任一命令回复包含 `Error` 或触发连续静默超时立即判定失败并返回 `False` 及失败行原文，严禁覆盖更新 `runtime_state["active_config"]`。
    2. 从 `radar_serial_thread()` 提炼纯可测的 TLV 帧解包与边界校验函数：逐个核对 `n_tlvs` 长度之和及单 TLV 载荷边界是否严格落入 `p_len - 40` 内；坏包/截断包记录到 `radar_health` 异常计数并丢弃，严禁送入 `LiveScanAssembler` 或录制有效帧。
  - **验收命令**：运行新增服务端解析/CLI 校验单测及 `test_radar_health*.py`、`test_radar_replay.py`、`test_audit_scan_capture.py`。

- [ ] **P1.3 预设 CFG 固化 + 表单联动修复 + 实时物理参数计算器**
  - **目标文件**：新增 `cfg_physics.py`、更新 `radar_app.html`（第 6253–6311 行等）、`Config/` 预设文件、新增 `test/test_cfg_physics.py` 及更新 `test/test_radar_app.py`
  - **实施内容**：
    1. 实现纯计算模块 `cfg_physics.py`（及前端同口径计算），根据 CFG 参数实时计算有效扫频带宽、理论距离格宽/分辨率 `ΔR`、512 格理论量程 `R_max`、`HPF1/2` 对应截止距离、chirp 占空比、零多普勒速度半宽、预估 UART 带宽占用率；占空比 > 50% 或预估 UART 占用 > 80% 时标红提示并默认阻断下发（提供显式确认覆盖开关）。
    2. 修复 `radar_app.html` 中 `syncFormToCfg()`：修改 `f_samples` 时同步更新 `frameCfg` 第 5 参数 `adcSamples`，多 TX 开关变更时同步/校验 `chirpCfg` 一致性。
    3. 在 `Config/` 固化 3 套标明“理论候选，待实机核验”的预设（近距靠泊 0–40 m、近中距精细 ~100 m `slope=18`、中远距避障 ~250 m `slope=7.5`），并通过单元测试校验全部预设无超限冲突。
  - **验收命令**：`.venv\Scripts\python.exe -B -m unittest discover -s test -p test_cfg_physics.py -v` 与 `test_radar_app.py`。

- [ ] **P1.4 接入 O05 格点轮询 + `rf_latency_s` / `device_time_cpu_cycles` 时基 + CW/CCW 延迟拟合 CLI**
  - **目标文件**：`radar_server.py`（第 418–458 行）、`scan_registration.py`、`live_scan.py`、新增 `tools/calibrate_scan_latency.py`、相关单元测试
  - **实施内容**：
    1. 在 `qd4310_scan_loop` 中通过显式配置开关接入 `qd4310_motor.py` 已实现的 `next_status_poll()`，按目标 RPM 自适应轮询周期，默认安全门限与开关策略保持向后兼容。
    2. 在 `scan_registration.py` 与 `live_scan.py` 新增显式 `rf_latency_s`（默认 `0.0`）补偿参数及基于包头 `device_time_cpu_cycles` 的去抖时基实验开关。
    3. 新增纯离线 CLI 工具 `tools/calibrate_scan_latency.py`，基于 CW/CCW 双向扫描录制拟合估计总链路时延与机械零偏，附完整单测。
  - **验收命令**：`test_encoder_poll_simulation.py`、`test_live_scan.py` 及新增延迟校准单元测试。

---

## 3. Phase 2：极坐标高速渲染与 2D 成像/检测/航迹闭环（纯软件）

- [ ] **P2.1 极坐标 LUT `ImageData` 渲染器 + 紧凑增量传输**
  - **目标文件**：`radar_app.html`（第 3940–4025 行及 WS 发送/接收）、`radar_server.py`（第 1587–1648 行）、`live_scan.py`、`test/test_radar_app.py`
  - **实施内容**：将 `paintIntensityPpi()` 从逐格 `Path2D.arc()` 绘制替换为预计算极坐标查表直接写入 `ImageData`，严格保留“未采样方位留白”、盲区掩膜、画面旋转及点击命中检查；将 `intensity_ppi` 增量推流升级为紧凑二进制或紧凑 Typed 编码（保持现有 JSON 结构兼容及测试通过）。
  - **验收命令**：`test_radar_app.py` 全部浏览器回归（含旋转、范围切换、历史回放与缺口点击）及服务端流式测试。

- [ ] **P2.2 固定 dB 动态范围窗 + 2D 极坐标 OS-CFAR 红绿叠加 + 跨圈平滑 + 实验性方位锐化**
  - **目标文件**：新增 `polar_intensity_dsp.py`、更新 `radar_app.html`、新增 `test/test_polar_intensity_dsp.py`
  - **实施内容**：实现纯 Python 信号处理模块（TI Q9 对数计数转相对 dB、带保护单元的极坐标距离-方位 OS-CFAR、跨圈指数平滑、基于实测 `PSF(Δθ)` 的截断 Richardson-Lucy 实验性方位锐化）；在前端提供固定 dB 增益/动态窗（取代跨 360° 浮动中位数扣除）以及“原始强度（绿）+ OS-CFAR 门限/检出（红/黄）”分层视图，不修改原始数据。
  - **验收命令**：`.venv\Scripts\python.exe -B -m unittest discover -s test -p test_polar_intensity_dsp.py -v` 与 `test_radar_app.py`。

- [ ] **P2.3 强度检出 → 聚类 → 多目标连续跟踪闭环**
  - **目标文件**：新增 `polar_target_tracker.py`、更新 `radar_app.html`、新增 `test/test_polar_target_tracker.py`
  - **实施内容**：将 P2.2 极坐标 OS-CFAR 检出单元进行聚类与质心提取（距离、方位、信杂比、面积），接入基于 Kalman + 关联门限 + M/N 起批与丢批规则的跟踪器，在 TLV2 PPI 视图中叠加目标框、ID 与航迹尾迹，并以固定种子合成海杂波+目标序列回归。
  - **验收命令**：`.venv\Scripts\python.exe -B -m unittest discover -s test -p test_polar_target_tracker.py -v`。

- [ ] **P2.4 1 rpm 方向图实测分析工具**
  - **目标文件**：新增 `tools/measure_beam_pattern.py`、新增 `test/test_measure_beam_pattern.py`
  - **实施内容**：读取 1 rpm 旋转录制与参考距离格/范围，输出双程与单程 3 dB / 6 dB 波束宽度、主瓣角度偏差、第一旁瓣电平（SLL）以及供 P2.2 使用的归一化 `PSF(Δθ)` JSON（兼容实录抽查与合成夹具）。
  - **验收命令**：`.venv\Scripts\python.exe -B -m unittest discover -s test -p test_measure_beam_pattern.py -v`。

---

## 4. Phase 3：77 GHz PTFE 柱面透镜参数化设计脚本（与软件并行）

- [ ] **P3.1 77 GHz PTFE 双曲面柱面透镜与可调焦卡座生成器**
  - **目标文件**：新增 `hardware/lens/generate_ptfe_lens.py`、`hardware/lens/geometry_report.json`、新增 `test/test_ptfe_lens_geometry.py`、更新 `.gitignore`（追加忽略 `hardware/**/*.step`）
  - **实施内容**：仿照 `hardware/radome/generate_radome.py` 实现方案 A（保持 90° 滚转、竖直压缩 `±30°→±8°`，`D=32 mm, f=26 mm`）与方案 B（0° 正装、水平压缩 `±30°→~3.2°`，`D=80 mm, f=60 mm, n=1.442`）双曲面平凸透镜与 ±5 mm 调焦滑槽卡座脚本；核验网格封闭性与现有雷达罩内径 `210 mm` 旋转零干涉。仓库仅追踪 `.py`、`.json` 与测试，不提交 `.stl`/`.step`/`.png`。
  - **验收命令**：`.venv\Scripts\python.exe -B -m unittest discover -s test -p test_ptfe_lens_geometry.py -v`。

---

## 5. Phase 4：J9 以太网 `RPF1` 在线接入 + 船体运动补偿 + 板端 1D FFT 固件规格

- [ ] **P4.1 数据源抽象与 `TcpRpf1Source` 在线接入**
  - **目标文件**：`radar_server.py`、`profile_stream.py`、新增 `test/test_tcp_rpf1_source.py`
  - **实施内容**：在 `radar_server.py` 中抽象 `SerialTlvSource` 与 `TcpRpf1Source`，将 `profile_stream.py`（`RPF1`）作为显式开关数据源接入 `LiveScanAssembler`（串口仍保持默认），使用 `127.0.0.1` 回环集成测试验证 400–800 条/s 剖面在线组装。
  - **验收命令**：`.venv\Scripts\python.exe -B -m unittest discover -s test -p test_tcp_rpf1_source.py -v` 与 `test_profile_stream.py`。

- [ ] **P4.2 IMU/GNSS 航向去畸变与强度航迹相机投影**
  - **目标文件**：`scan_registration.py`、`live_scan.py`、`radar_server.py`、相关测试
  - **实施内容**：在 `scan_registration.py` 增加可选外部航向插值补偿 `yaw_world = yaw_turntable + heading_imu(t)`（默认关闭，缺新鲜姿态时不伪造补偿），并将 P2.3 强度航迹统一接入 `camera_projection_metadata` 门控流程。
  - **验收命令**：运行 `test_scan_registration.py`、`test_live_scan.py`、`test_radar_camera_replay.py`。

- [ ] **P4.3 AWR2944P 板端 1D Range FFT + 4RX 相干合成 + J9 `RPF1` 固件规格与 C 补丁草案**
  - **目标文件**：新增 `docs/plans/awr2944p_1d_fft_j9_rpf1_firmware_spec.md` 及参考补丁源码目录（若无法在本机完成 TI MCU+ SDK 交叉编译，必须在文档明确标注交叉编译环境依赖）
  - **实施内容**：给出 TI `mmwave_mcuplus_sdk` `mmw_demo` 的精确修改方案：保留 1D HWA Range FFT（或跨多普勒最大能量投影）与 4RX 相干合成，通过 J9 千兆以太网按 `RPF1` 帧格式输出 400–800 条/s 剖面并附带硬件单调时钟戳；交叉编译、烧录与实机测试划归硬件验收门。
  - **验收命令**：核对规格文档与 `profile_stream.py` 字段字节序/CRC 合同一致性检查测试。

---

## 6. 硬件验收门（自动开发禁止伪造；所有纯软件项 `[x]` 后暂停定时任务并汇总现场核验清单）

- [ ] **H1 O04 成对实录闭环**：同设置、同扇区、带可靠方位的有角反/无角反成对录制（通过 `tools.preflight_tlv2_pair`）。
- [ ] **H2 CW/CCW 延迟与透镜/TX 方向图实测**：CW/CCW 30 rpm 双向扫描标定 `rf_latency_s`；`txMask = 1 / 13 / 15` 与加/去透镜 1 rpm 方向图实测；`rf_test_coupons.stl` 雷达罩透波衰减实测。
- [ ] **H3 200 Hz 串口/J9 实机极限压力与水上 200 m 实测**：验证实机点云并发带宽、固件烧录吞吐、高速机械稳定性与实际水面浮标/小艇 `P_D`/`P_FA` 统计。
