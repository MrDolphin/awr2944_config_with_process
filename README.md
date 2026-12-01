# AWR2944 船载雷达点云项目

本仓库用于 AWR2944 雷达在树莓派上的 WebSocket 服务、网页 PPI 点云显示、离线回放分析和后续船载避障/泊船验证。

## 当前开发分支

当前主要开发分支：

```bash
feat/codex
```

第一次接收代码时建议先确认分支：

```bash
git clone https://github.com/MrDolphin/awr2944_config_with_process.git
cd awr2944_config_with_process
git checkout feat/codex
git status --short
```

说明：

- 本分支包含网页端 `radar_app.html`、树莓派服务端 `radar_server.py`、离线回放分析、目标簇稳定性和最近表面距离显示等功能。
- 当前仓库是开发源。树莓派上可以不安装 Git，通过 `scp` 从电脑同步文件。
- 不要在未确认硬件安全边界前启动电机、修改 GPIO 极性或更改运动安全参数。

## 目录要点

```text
radar_app.html                 # 网页端 PPI/离线回放界面
radar_server.py                # 树莓派 WebSocket + 雷达串口服务
radar_replay.py                # 离线采集列表、帧读取和分析
radar_runtime.py               # 运行时配置、采集记录等基础能力
radar_control.py               # 雷达配置保存/读取/下发控制
radar_health.py                # 服务健康状态
Config/                        # 雷达 cfg 配置文件
captures/pointcloud_logs/      # 默认点云采集目录
deploy/radar.service           # systemd 服务模板
deploy/setup_rpi.sh            # 树莓派依赖和服务安装脚本
tools/deployment_preflight.py  # 只读部署预检脚本
test/                          # 自动化测试
```

## QD4310 USB 电机控制（树莓派）

网页左侧的“QD4310 USB 电机控制”支持设置 0.1–30 rpm、启动、运行中更新转速和停止。启动前可选择旋转方向：按 QD4310 手册，正速度为逆时针，负速度为顺时针；运行中必须先停机才能切换方向，具体机械视角仍需台架确认。网页只发送控制请求；真正的串口由 `radar_server.py` 在树莓派上打开。该功能默认关闭，服务启动参数没有 `--qd4310-port` 时会拒绝启动电机。USB 连接只承担控制通信；QD4310 仍需按其 XT30 供电规格独立供电。[QD4310 产品说明](https://www.qdrive.com.cn/products/qd4310/)

运行中服务约每 0.2 秒发送只读 `status`，从电机返回的 `Angle`（rad）换算并显示单圈角度，过期或无效数据不显示为实时角度。手册说明这个角度在 0–2π 内回绕；它不是船体绝对方位，也没有自动完成转台零位标定、传动比校验、跨圈展开或雷达帧时间同步。界面中的“每帧理论转角”仍只是按指令 RPM 估算。正式做 360° 点云拼接之前，需要用实测转台方位和时间戳验证这些条件。当前半圈后停转的原因也尚未通过这项软件改动确定。

接线后先在树莓派上确认稳定设备路径，避免把雷达的 XDS110 串口误选为电机：

```bash
ls -l /dev/serial/by-id/
python3 -m serial.tools.list_ports -v
```

在部署环境文件 `/etc/default/radar-camera` 的 `RADAR_CAMERA_ARGS` 中，保留现有雷达/相机参数并添加 `--qd4310-port auto`；服务模板已将 `pi` 加入 `dialout` 附加组。每次点击网页启动电机时，程序只识别 VID:PID 为 `0483:5741` 且产品名包含 `QDrive` 的设备，并优先打开对应的 `/dev/serial/by-id/` 路径。更换为另一台 QD4310 后通常无需修改配置；找不到设备或同时接入多台时会拒绝使能。若需要同时接入多台电机，应为各轴明确指定各自的 `/dev/serial/by-id/` 路径，不能使用自动选择。仍可用 `--qd4310-port <实际设备路径>` 手动指定单台设备。重启服务后，网页状态不再提示“未配置串口”。

若当前只插了 QD4310、没有连接雷达 XDS110，还需临时追加 `--motor-only`。此模式不探测或打开任何雷达串口，但仍启动 WebSocket 和已启用的相机服务；网页可以控制电机，不会收到实时雷达点云。之后连接雷达时移除 `--motor-only` 并重启服务。即使在正常雷达模式，雷达端口探测也会排除所有识别出的 QDrive 串口，避免把电机当成雷达 CLI 口。

首次验收请由操作员在可随时断电的台架上进行：断开雷达平台负载或确保转台安全，输入 1 rpm，点击“启动电机”，观察方向和转速，再点击“停止电机”并确认实际停转。服务端启动时发送 `enable` 和 `ctrl speed <rpm>`；停止时发送 `ctrl speed 0` 和 `disable`。这两条停止指令尚需按当前电机固件在实机确认；网页断开或软件退出不能替代硬件急停。界面的“每帧理论转角”只按指令转速估算，未作为实测编码器角度参与点云旋转。

### TLV2 PPI：试验用帧号时标

默认仍用主机解包时标。要做台架 A/B 对照，由现场操作员确认停止转台与录制后，在使用本仓库 systemd 模板的树莓派 `/etc/default/radar-camera` 新增一行 `RADAR_EXPERIMENTAL_FRAME_CLOCK=1`（保留原有 `RADAR_CAMERA_ARGS`），再执行 `sudo systemctl restart radar.service`。刷新网页，在网页下发同一份已验证的标准 CFG（单条 `frameCfg`、`dfeDataOutputMode 1`），确认成功后再开启逐帧配准并按正常受控流程采集。服务重启后需要重新在网页下发 CFG；试验开启时，运行或录制中拒绝通过网页换 CFG。

TLV2 PPI 应显示“试验时标：帧号 × CFG 周期 …（非 RF 时间）”。试验只改编码器配准选用的时间，原始解包时间仍用于记录和原始帧匹配；实测编码器的插值与拒绝门限保持不变。断帧不补线，已结束圈的迟到帧不回填。用同 CFG、同转速分别记录两组，比较 `turn_diagnostics.jsonl` 中各圈有效线数、最大缺口和拒绝原因；缺口变窄不等于绝对方位准确。该模式未标定 RF/编码器延迟，不用于正式导航。

**回退：** 确认停转并结束录制后，把 `RADAR_EXPERIMENTAL_FRAME_CLOCK` 改回 `0`（或删除该行），重启 `radar.service`；不需要回退 Git 或改雷达 CFG。

**局部缺口与整图重置：** 编码器区间超限但两端能确认方向和未回绕的角行程时，受影响的帧仍被拒绝；端点行程只用于淘汰一圈以前的观测，不用于补画缺口。真正的整图重置会单独写入采集目录的 `map_resets.jsonl`，不混入逐帧配准事件。核对 `metadata.json` 的 `map_resets` 和 `dropped_map_resets`。事件时间为主机单调时间；没有雷达帧直接触发时，`trigger_frame_num` 为空，`last_seen_frame_num` 仅供关联。网页计数以当前配准会话为范围。

## 船载平面海面仿真 V0.1

V0.1 用于验证 1 m 安装高度、固定向下俯角和 AWR2944PEVM 近似方向图对平面海面覆盖及相对功率的影响。它使用单位 `sigma0`、双程方向图和 `R^-4` 权重，不是经过造浪池或海试校准的绝对海杂波模型，也不包含动态波浪、ADC、Range-Doppler、AoA 或 CFAR。

安装独立的仿真依赖：

```powershell
python -m pip install --user -r requirements-simulation.txt
```

运行 Python 基准扫描：

```powershell
python -m simulation.run_v01 `
  --config simulation/configs/baseline_1m.json `
  --run-id manual_baseline_1m
```

默认扫描安装俯角 `0°、3°、5°、8°、10°`，并把结果写到 `simulation/stages/v01_flat_sea_geometry/results/python/<run_id>/`。已存在的 `run_id` 会被拒绝，防止覆盖历史结果。HDF5 放在 `data/`，PNG 放在 `figures/`，运行根目录保留配置、环境、摘要和验收记录。HDF5 明确区分 `/truth` 几何真值、`/processed` 相对功率与 `/radar` CFG 元数据。V0.1 会解析并记录实际 CFG，但尚不使用这些波形参数生成 ADC 回波。

MATLAB R2025a 图形界面中运行：

```matlab
% 先把 MATLAB 当前目录切换到你要运行的 worktree 根目录
repoRoot = pwd;
cd(fullfile(repoRoot, 'simulation', 'matlab'))
results = runtests('test_run_v01.m');
assertSuccess(results)
run_v01("", "manual_matlab_baseline_1m")
```

使用 Python 渲染 MATLAB 生成的单个 HDF5：

```powershell
python -m simulation.run_v01 --plot-hdf5 simulation/stages/v01_flat_sea_geometry/results/matlab/manual_matlab_baseline_1m/data/pitch_05p0_deg.h5
```

设计、坐标定义、假设和验收阈值见 `docs/plans/2026-08-18-awr2944p-v01.md`；跨阶段产物规范见 `docs/plans/2026-08-18-simulation-stage-artifacts.md`。

## 网页端部署

网页端是单文件 `radar_app.html`。如果只修改了网页界面，不需要重启树莓派服务，只需覆盖 HTML 并强制刷新浏览器。

当前已知树莓派地址：

```text
http://172.20.10.10:8765
```

从 Windows 开发机同步网页文件到当前直部署目录 `/home/pi`：

```powershell
scp "D:\hp-laptop\USV\awr2944_config_and_process_with_trace_codex\radar_app.html" pi@172.20.10.10:/home/pi/radar_app.html
```

浏览器打开或强制刷新：

```text
http://172.20.10.10:8765
```

如果树莓派使用受管项目目录 `/home/pi/camera_web_fusion`，则改为：

```powershell
scp "D:\hp-laptop\USV\awr2944_radar_camera_web_fusion\radar_app.html" pi@172.20.10.10:/home/pi/camera_web_fusion/radar_app.html
```

## 树莓派设备端部署

### 1. 准备部署目录

使用独立 Git 检出目录，避免将单个脚本复制到 `/home/pi`：

```bash
git clone --branch codex/radar-camera-web-fusion https://github.com/MrDolphin/awr2944_config_with_process.git /home/pi/camera_web_fusion
```

后续通过 Git 更新该目录中的代码；首次安装服务时执行：

```bash
cd /home/pi/camera_web_fusion
sudo env APP_DIR=/home/pi/camera_web_fusion bash ./deploy/setup_rpi.sh
```

### 2. 安装运行依赖和 systemd 服务

在树莓派项目目录下执行：

```bash
sudo env APP_DIR=/home/pi/camera_web_fusion bash ./deploy/setup_rpi.sh
```

脚本会做以下事情：

- 安装 `python3`、`python3-serial`、`python3-websockets`
- 安装 `deploy/radar.service` 到 `/etc/systemd/system/radar.service`
- 设置服务开机可用
- 不会修改 Wi-Fi、IP、网关等网络配置

### 3. 部署前只读预检

硬件未接入时：

```bash
python3 tools/deployment_preflight.py --config Config/<profile>.cfg
```

雷达 USB 已接入后：

```bash
python3 tools/deployment_preflight.py --config Config/<profile>.cfg --require-ports
```

默认检查项包括：

- Python 依赖：`serial`、`websockets`
- 配置文件是否存在且为 `.cfg`
- 采集目录是否可写
- 剩余磁盘空间是否足够
- `/dev/ttyACM0` 和 `/dev/ttyACM1` 是否存在
- WebSocket 端口 `8765` 是否可绑定

### 4. 启动和检查服务

启动服务：

```bash
sudo systemctl start radar.service
```

查看状态：

```bash
sudo systemctl status radar.service --no-pager
```

查看日志：

```bash
journalctl -u radar.service -n 80 --no-pager
```

持续查看日志：

```bash
journalctl -u radar.service -f
```

重启服务：

```bash
sudo systemctl restart radar.service
```

### 配置面板上传到 GitHub

选中一个已保存的 `.cfg` 后可以从雷达服务所在设备删除该文件。正在运行的配置需要先切换运行配置。需要上传编辑后的内容时，先点「保存场景」，再点「上传到 GitHub」。上传将该文件写到指定分支的 `Config/` 目录，同名文件更新，相同内容沿用已有版本。

GitHub 上传默认关闭。启用时，在树莓派创建仅 root 可读写的 `/etc/radar-config-github.env`，例如先用 `sudo touch` 和 `sudo chmod 600` 创建文件和设置权限，再用 `sudoedit` 填写以下变量。分支须已存在，令牌使用仅对目标仓库授予 **Contents: Read and write** 的细粒度令牌。

```ini
RADAR_CFG_GITHUB_REPOSITORY=MrDolphin/awr2944_config_with_process
RADAR_CFG_GITHUB_BRANCH=radar-configs
RADAR_CFG_GITHUB_TOKEN=填入令牌
```

使用 `sudo systemctl edit radar.service` 添加以下设置。仅在 WebSocket 服务限受信任操作员访问的网络中启用，因为连接该服务的客户端可以触发上传。

```ini
[Service]
EnvironmentFile=/etc/radar-config-github.env
```

在设备维护窗口重启 `radar.service`，然后重新连接网页。上传成功后面板会显示 GitHub 文件链接。直接在终端启动服务时，向进程提供相同的三个环境变量即可。

## 旧直部署迁移

若现有 `radar.service` 仍引用 `/home/pi/radar_server.py`，先记录实际命令，再在维护窗口安装 `/home/pi/camera_web_fusion` 的受管服务。不要继续手工覆盖旧 `/home/pi` 脚本；新服务必须从受管 Git 检出启动。

确认服务实际命令：

```bash
ps -ef | grep radar_server
systemctl cat radar.service
```

## 常用访问和排错

SSH：

```bash
ssh pi@172.20.10.10
```

网页：

```text
http://172.20.10.10:8765
```

查看服务是否占用端口：

```bash
ss -lntp | grep 8765
```

查看雷达 USB：

```bash
ls -l /dev/ttyACM*
```

查看采集目录空间：

```bash
du -xhd1 /home/pi | sort -h
df -h
```

## 树莓派管理 Wi-Fi 与现场热点切换

树莓派的两个网络用途必须分开：`wlan0` 只负责 PC SSH、Git 和文件同步；
`eth0` 固定保留给 DCA1000（`192.168.33.30/24`）。现场切换只能操作
`wlan0`，不能把 DCA1000 接口用于普通联网。

在树莓派项目目录中安装并运行网络切换工具：

```bash
chmod +x tools/pi_network_mode.sh

# 只读查看当前模式、地址和 DCA1000 路由
tools/pi_network_mode.sh status

# 现场离线模式：启用已手动建立并验证过的 Pi 热点
sudo tools/pi_network_mode.sh hotspot

# 需要 Git pull 或联网时：切回已保存的实验室 Wi-Fi 或手机热点
sudo tools/pi_network_mode.sh wifi WLAN-DHSYS
sudo tools/pi_network_mode.sh wifi oneplus-hotspot
```

`hotspot` 和 `wifi` 都会切换 `wlan0`，所以当前 SSH 会断开。这是预期行为：

- 热点模式下，将 Windows PC 连接到 `radar-pi-ap`，然后使用 `ssh pi@10.42.0.1`。
- 切回实验室/手机 Wi-Fi 后，重新用该网络为树莓派分配的地址 SSH；此前实验室地址为 `172.20.10.10`，但应以实际 DHCP 地址为准。

该脚本只使用现有 NetworkManager 保存的连接配置，不写入或显示 Wi-Fi 凭据；
不会修改 `eth0`、DCA1000 IP、雷达 CFG 或采集状态。建议热点不要开机自动抢占
`wlan0`：

```bash
sudo nmcli connection modify radar-pi-ap connection.autoconnect no
```

## 开发和验证

完整测试会导入 V0.1 的 NumPy、h5py 和 Matplotlib；首次运行前先安装仿真依赖：

```powershell
python -m pip install --user -r requirements-simulation.txt
```

本地运行完整测试：

```bash
python -m unittest discover -s test -v
```

网页端单文件变更通常只需要：

1. 本地检查 JavaScript 语法或运行测试。
2. `scp radar_app.html` 到树莓派。
3. 浏览器强制刷新。

服务端 Python 变更通常需要：

1. 同步相关 `.py` 文件。
2. `sudo systemctl restart radar.service`
3. 查看 `journalctl -u radar.service -n 80 --no-pager`

## 安全边界

- 不要在无人看守时启动电机扫描。
- 不要在未标定前假设编码器计数、转向极性、安全端点或线束余量。
- 不要把离线回放中显示的候选簇直接当成避障真值；应优先使用稳定簇、最近表面距离和现场实测距离做交叉验证。
- 任何实际泊船/避障策略上线前，应保留人工接管和物理急停方案。
