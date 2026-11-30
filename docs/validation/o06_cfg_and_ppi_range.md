# O06：CFG 检测门限、PPI 显示半径与 TLV2 距离轴

网页已有「显示范围」下拉框；本阶段保留原控件和默认值，加只读核对命令与浏览器断言。

| 项目 | 来源和口径 |
| --- | --- |
| 配置的检测距离过滤区间 | `cfarFovCfg` 的距离条目。只表示 CFG 配置，不能证明设备已应用，也不能证明目标检出距离。 |
| 请求的 PPI 显示半径 | 网页选档，例如 15 m；只改变画布显示。实时 TLV2 可显示到选定半径，超出已有距离剖面的部分没有回波；历史 TLV2 将选档限制在归档剖面最后一个格内。没有米制标尺时选档不参与换算。 |
| TLV2 理论格宽和距离轴 | 由 CFG 波形与 TLV2 格数算出。保守诊断只接受一致的实 ADC 和正频率半谱；浏览器的格宽算法支持全 FFT 格数，报告分别保留两种口径。都不是测距标定或检出验证。 |
| Range Profile | 右侧能量图继续使用完整剖面坐标，已有格宽时为米，否则为 bin；不会跟着 PPI 选档缩放。 |

## 只读运行

```powershell
$o06Capture = (Get-ChildItem docs/linux -Directory -Filter 'capture_20261120_150331*' | Select-Object -First 1).FullName
$o06Metadata = Join-Path $o06Capture metadata.json
& .venv/Scripts/python.exe -B -m tools.offline_range_axis --metadata "$o06Metadata" --tlv2-bins 512 --ppi-radius-m 15
```

也可用 `--cfg <文件>` 读取独立 CFG，代替 `--metadata`；报告标记该文件不能证明已经下发。应填写从有效 TLV2 读取的格数，不能从 CFG 检测门限倒推格数。命令只读输入并向终端输出 JSON。归档哈希不匹配时不信任内容；缺哈希时可列出明文参数，但不据此认定历史 PPI 有米制轴。

## 回归证据

- **浏览器夹具，非实机 200 m 检出：** 输入使用 200 m 的 CFG 距离门限；切换 PPI 到 15 m，近点图像缩放、超出圆形视窗的点不显示，但保留在原帧里。没有发送 WebSocket 请求，CFG 文本和提交内容不变，地图单元和点迹对象不重置。实时 TLV2 从 200 m 切换到 15 m 时，Range Profile 画布逐像素保持不变；缺标尺时 PPI 继续显示 bin，Range Profile 不变。
- **计算夹具：** 200 m 的 CFG 过滤上限、15 m 的预设和约 0.027915 m/bin 可同时存在。512 格时理论最后一格约 14.26 m；将实 ADC 短波形的距离过滤写成 200 m 不会改变 FFT 距离轴。故意输入 256 格时保留 200 m 配置条目，但不沿用米制距离轴。
- **11 月 20 日 15:03:31 实录：** 原包帧 #1926 的 TLV2 剖面有 512 格。归档 CFG 过滤上限为 15 m，理论格宽约 0.130271 m/bin，最后一格约 66.57 m；PPI 15 m 选档不影响右侧完整距离轴。该帧没有可用的方位配准，不是周扫覆盖或目标距离实测。核对前后 `metadata.json` 的 SHA-256 未变。

```powershell
& .venv/Scripts/python.exe -B -m unittest discover -s test -p test_offline_range_axis.py -v
& .venv/Scripts/python.exe -B -m unittest discover -s test -p test_radar_app.py -k ppi_display_range -v
& .venv/Scripts/python.exe -B -m unittest discover -s test
```
