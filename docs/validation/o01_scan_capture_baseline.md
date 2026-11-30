# O01 只读采集基线

本页记录原始归档的离线核验。计数以存档能支持的证据为准，不代表 RF 采集、实车或实船验收。代码入口是 `tools/audit_scan_capture.py`，只读输入并将 JSON 写到标准输出。

| 样本 | 索引帧 | 索引帧号断档 | 已核验 TLV2 | 确认无 TLV2 | TLV2 未判定 | 配准拒绝 | 无匹配配准事件 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| [11 月 9 日漏线](artifacts/o01_scan_capture_baseline/20261109_112501.json) | 586 | 0 | 586 | 0 | 0 | 3 | 1 |
| [11 月 19 日清图](artifacts/o01_scan_capture_baseline/20261119_153129.json) | 2,896 | 2 | 2,894 | 0 | 2 | 20 | 4 |

两份样本的记录器均报告 `dropped_frames=0`，仅表示其记录队列没有报告丢帧，不否定索引中的帧号断档。配准通过或拒绝来自已记录事件；使用帧号和主机单调时间匹配。没有匹配事件只表示本记录未观察到该帧的配准结果，不能当作拒绝，也不能据此断定某一角域未被 RF 采样。事件在记录边缘无索引对应时单列。

## 原包异常

偏移从 `frames.tlv` 文件开头按字节、从 0 起算。

| 异常帧 | 索引包偏移 | 包内候选下一帧头 | 下一帧头文件偏移 | 切片内可见字节 / 下一帧头声明长度 |
| --- | ---: | --- | ---: | ---: |
| 38314 | 806688 | 38315 | 808047 | 241 / 1632 |
| 40334 | 3716000 | 40335 | 3716527 | 1009 / 1536 |

两个索引切片的外层包头与索引相符，但内部 TLV 声明长度超出切片。切片内也出现了魔数、版本和平台一致的下一帧头，这两个帧号恰好不在索引中。异常已经存在于存档字节，不能仅归因于离线显示，也无法凭这两份文件确定问题发生在板端输出、传输还是接收切包。报告不尝试拼接或恢复这两帧，不为其生成 TLV2 或方位线。

## 复现

从 `codex/radar-camera-web-fusion` 工作树根目录执行：

```powershell
$py = '.venv/Scripts/python.exe'
$nov09 = Get-ChildItem docs/linux -Directory -Filter 'capture_20261109_112501*' |
  Select-Object -First 1 -ExpandProperty FullName
$nov19 = Get-ChildItem docs/linux -Directory -Filter 'capture_20261119_153129*' |
  Select-Object -First 1 -ExpandProperty FullName
if (-not $nov09 -or -not $nov19) { throw '缺少 O01 原始采集' }
& $py -B -m tools.audit_scan_capture $nov09
& $py -B -m tools.audit_scan_capture $nov19
& $py -B -m tools.replay_scan_timebases --live-assembler $nov09
& $py -B -m tools.replay_scan_timebases --live-assembler $nov19
```

审计输出可重复：没有生成时刻或机器绝对路径，已记录各输入的 SHA-256 和 CFG 快照校验。两份采集各运行两次结果一致。缺少原包时不能证明 TLV2 是否存在；缺少配准日志时相关计数为 `null`，不是 0。结构化报告以已索引包为范围，不重扫未索引字节来补帧。

11 月 9 日的严格原包回放仍能运行。11 月 19 日的严格回放预期失败，但现在会指出首个异常的帧号、文件偏移及 TLV 长度证据；需要完整问题清单时使用审计命令。索引级回放仍可作对照，但不是原包验证。逐帧跳过坏包的网页回放另见 [O02 历史强度回放](o02_historical_tlv2_replay.md)。
