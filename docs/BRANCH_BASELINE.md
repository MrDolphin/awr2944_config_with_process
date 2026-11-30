# 多 Worktree 分支基线与协作规范

本文档用于固定项目各 Git Worktree 的当前基线、职责边界及人机（用户 + Codex）协作规范，防止跨工作树误改或版本漂移。

## 1. 各 Worktree 基线总览（截至 2026-11-30）

| Worktree 路径 | 当前分支 | 基线 Tag / 提交 SHA | 当前工作区状态 | 职责边界 | 树莓派部署对应 |
|---|---|---|---|---|---|
| `D:\hp-laptop\USV\awr2944_radar_camera_web_fusion` | `codex/radar-camera-web-fusion` | Tag `v0.2.0-o01-o08-offline`（代码基线 `7bde928`，含前置 `.gitignore` `f594935`、O01–O06 `41b7038`、O07–O08 `3a889e6` 及本文档提交） | 干净（实录/截图/产物已纳入 `.gitignore`，尚未推送远端） | 网页 UI、TLV2 强度 PPI、实时/离线回放、编码器配准、相机融合、MAS10 对标持续迭代（**后续主开发工作树**） | 待将已验证节点同步至树莓派服务目录（现场曾运行试验配置，详见第 3 节） |
| `D:\hp-laptop\USV\awr2944_config_and_process_with_trace_codex` | `feat/codex` | `a62a79f`（2026-10-30，相对 `origin/feat/codex` `ahead 58, behind 3`） | 含 56 项本地未提交变动 | 通用应用、部署脚本与历史采集工具主树；与网页分支跨树同步必须经逐项评审后 `cherry-pick`，禁止整目录覆盖 | 原采集/部署脚本基线 |
| `D:\hp-laptop\USV\awr2944_sea_clutter_v02` | `codex/sea-clutter-v02` | `7600c96`（2026-09-12） | 含 23 项本地未提交变动（含 O09 报告与研究文档） | 分阶段海杂波仿真、仿真单元测试及 O09 海杂波连续性评估（294 项测试中 293 通过、1 跳过） | 仅 PC 仿真与离线研究，不直接部署树莓派 |
| `D:\hp-laptop\USV\awr2944_config_and_process_with_trace` | `feat/rpi-deployment-usb-wifi` | `aacfee5`（2026-07-14） | 含 19 项历史本地修改 | 历史硬件参考树；仅只读参考接线或旧测试逻辑，严禁在此开展新功能开发 | 历史树莓派参照 |

## 2. 人 + Codex 协作防版本混乱规范

1. **单一主迭代入口**：
   - 后续 Phase 1–4 网页、服务端、配准与渲染升级，统一在 `D:\hp-laptop\USV\awr2944_radar_camera_web_fusion` 的 `codex/radar-camera-web-fusion` 分支体系上推进，以 `v0.2.0-o01-o08-offline` 为锚点。
   - 禁止同时在 `feat/codex` 与 `codex/radar-camera-web-fusion` 并发修改同一模块。
2. **短期特性分支 + 回归门禁**：
   - 较大特性从基线切出短期分支（如 `codex/p1-200hz-guardrails`、`codex/p2-ppi-lut-cfar`），按“先失败测试 → 最小实现 → 全量测试通过”完成后合回 `codex/radar-camera-web-fusion`。
   - 每次合回必须同步更新 [CHANGELOG.md](../CHANGELOG.md) 并打新的附注标签（`git tag -a <version> -m "..."`），标明测试通过数与未实测边界。
3. **派单与提交前必检**：
   - 每次让 Codex 开始新任务前，必须先检查 `git branch --show-current` 与 `git status --short`。
   - 每次 `git commit` 前必须检查 `git diff --cached --name-only`，确认未把 `docs/linux/`、`记录/`、`docs/validation/artifacts/`、`*.docx`、`*.stl`、`*.png` 等大数据或可生成产物误提交。
4. **跨分支同步原则**：
   - 若 Phase 1/2 中通用模块（如雷达串口校验、配置管理、编码器调度）需要回流 `feat/codex`，须在独立评审后按提交 `cherry-pick` 并单独运行该工作树测试，不得直接复制目录。

## 3. 已知现场试验记录与未入库配置边界

- **现场试验配置 `4TX_4RX_400m_v1.cfg`**（操作者 2026-11-30 提供截图与文本，尚未作为已验收预设提交进 `Config/`）：
  - 核心参数：`76 GHz` 起始、`idle=10 μs`、`ramp=49 μs`、`slope=4.5 MHz/μs`、`1024` 采样点、`25 MSps`、`hpfCornerFreq1/2 = 1 1`、`rxGain=174`、`chirpCfg ... 15`（4TX 齐发）、`frameCfg 0 0 32 0 1024 5 1 0`（5 ms / 200 Hz）。
  - 截屏观测：30 rpm 下显示单圈 404 条有效 TLV2 方位线、0 原始缺帧、0 配准拒绝、最大缺口 1.08°、PPI 显示范围设为 30 m（对应 512 格理论轴 415.6 m、理论格宽 ~0.813 m/bin）。
  - 边界声明：以上仅为现场单次界面截屏记录，尚未完成 UART 满载压测（开点云环境下 200 Hz 串口带宽风险）、3TX/4TX 方向图对比及水面目标统计验收。
