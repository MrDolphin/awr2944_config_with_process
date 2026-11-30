# O08：雷达与相机离线回放对齐

新增单独的离线播放器，不改现场网页、在线配对、投影开关和标定。画面左侧为同一条雷达记录的 x/y 点云，右侧为该条记录所引用的 JPEG。顶部显示雷达帧号、相机候选帧号、相机减雷达的有符号时间差、配对状态和标定状态。

## 回放已有同步记录

输入必须是已经结束的「同步记录」会话，不是仅含点云的 `capture_*`。需要 `session_metadata.json`、`radar_frames.jsonl`、`fusion_index.csv` 和 `camera_frames/`。在项目已有 Pillow 的 Python 环境运行；不需要启动网络服务，输出目录应是新目录，且不能在会话目录内。

```powershell
$o08Session = 'D:/captures/radar_camera_YYYYMMDD_HHMMSS'
& .venv/Scripts/python.exe -B -m tools.fusion.radar_camera_replay "$o08Session" 'docs/validation/artifacts/o08-my-session' --start-index 0 --limit 30
```

打开导出的 `index.html` 即可逐帧、播放／暂停、按索引跳转；`pairs.json` 保存每条配对与拒绝原因，`COMPLETE` 在两个文件都写完后生成。单次最多 200 条记录、内嵌 JPEG 原文件合计最多 32 MiB；超限时缩小窗口。可用 `--offset-ms` 明确加上相机时间的假设偏移，界面同时显示原值和调整值；这不会修改归档或把未通过配对的旧记录升级为可投影。

## 配对和投影边界

- 只复核归档索引指向的相机帧，交叉核对 JSONL、CSV、时间戳和 JPEG。没有保存的画面不由相邻帧替代，缺图会保留本帧的雷达点云和缺图原因。
- 使用现有 `radar_camera_sync.py`、沿用归档的接收时钟阈值。默认录制门限是相机与雷达绝对时间差 ≤50 ms 才接受，超过只显示拒绝状态；时间回退和相机帧号跨时标重复时，后续记录保持拒绝，即使直接跳过异常发生的那一条。
- 默认不投影；需要显式传 `--calibration`，并同时满足可靠配对、有效内外参、真实 JPEG 尺寸一致。若归档已带外参哈希，所选文件也必须与其一致。固定相机还需要新鲜的录制姿态，当前投影函数只补偿偏航，不能用它处理非零俯仰或滚转。
- 本页帧差基于树莓派接收时钟；不是 RF、曝光时间或硬件触发同步。能计算投影也不代表装船外参或实机时延通过验收。

## 本轮证据

在两棵开发工作树内没有找到包含同步索引和 JPEG 的实际会话。本阶段使用真实录制器写出了合成时钟和可解码 JPEG 的夹具，覆盖正常配对、偏移、缺图、回退、相机编号复用和有效／无效外参。

示例 5 帧：1 帧已配对（原始帧差 +10 ms）、1 帧超出正常配对阈值（+60 ms，图像留空）、1 帧 JPEG 缺失、2 帧因时间回退而拒绝。显式传入合成外参时，有效帧的光轴点投影到 (32, 24)；未提供外参时一个投影点也不画。

- `artifacts/o08-offline-replay-demo/without-extrinsics/index.html`：合成例，无外参。
- `artifacts/o08-offline-replay-demo/with-synthetic-extrinsics/index.html`：合成例，使用合成外参。

```powershell
& .venv/Scripts/python.exe -B -m unittest discover -s test -p 'test_radar_camera*.py' -v
& .venv/Scripts/python.exe -B -m unittest discover -s test
```
