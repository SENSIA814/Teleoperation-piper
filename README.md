# Teleoperation-piper

用 **PICO 4 Ultra 的两个手柄分别操控两台 PiPER**。一台 Ubuntu 电脑运行遥操服务，头显用浏览器进入 XR。需要采集示范时，在第二个终端启动录制，每次保存一条轨迹。录制结束后，遥操可以继续运行。

| 想做什么 | 从哪里开始 | 会向机械臂发指令吗 |
| --- | --- | --- |
| 只有电脑，先验证环境 | [本机模拟自检](#offline) | 不访问 CAN |
| 戴上头显练习操作 | [连接 PICO](#pico) | `simulate` 不访问 CAN |
| 核对左右臂和运动方向 | [检查 CAN 和只读预览](#preview) | `check` 和 `preview` 只监听 |
| 让机械臂跟随手柄 | [真机操作](#real) · [按键表](#keys) | `real` 会访问控制器，按 E 后可使能并运动 |
| 保存双腕 RGB 和双臂数据 | [独立录制指南](recorder/README.md) | 录制程序只监听 CAN |

> [!WARNING]
> **跟随和回零都没有双臂间防碰撞检查。** 模型预览无法判断桌面、人员或工装是否挡住路径。真机操作前请核实固定、支撑、全程净空、夹爪区域和独立急停，确保没有其他程序发送控制指令。**P 暂停、Q 退出均不会自动失能**，也不能代替硬件急停。首次使用请先阅读 [PiPER 使用手册](https://new.agilex.ai/raw/upload/20241017/%EF%BC%88%E5%B7%B2%E5%8E%8B%E7%BC%A9%EF%BC%89%E6%AD%A3-PiPER%E4%BD%BF%E7%94%A8%E6%89%8B%E5%86%8C_%E4%B8%AD%E6%96%87%E7%89%880925_52071.pdf)。

<a id="offline"></a>
## 1. 安装和本机模拟自检

下文使用 Ubuntu、Bash 和 Python 3.10。遥操无需 ROS、MoveIt 或相机。真机使用两路独立的 Linux SocketCAN 接口和支持 PiPER V3 协议的控制器。录制额外需要两台 RealSense D405。

```bash
sudo apt update
sudo apt install -y git python3 python3-venv python3-pip openssl iproute2 can-utils libgl1 libglib2.0-0
git clone https://github.com/SENSIA814/Teleoperation-piper.git
cd Teleoperation-piper
chmod +x teleop/start.sh teleop/cert.sh recorder/record.sh
cd teleop
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.lock
```

在本项目独立虚拟环境中，为 TeleopXR 1.3.5 的模式选择页标注 **PiPER**。以下命令只替换页面标题文字。重装此依赖后需重新执行。

```bash
DIST=.venv/lib/python3.10/site-packages/teleop_xr/dist
sed -i 's#tracking-tight">TeleopXR</h1>#tracking-tight">PiPER | TeleopXR</h1>#' "$DIST/index.html"
sed -i 's#tracking-tight",children:"TeleopXR"#tracking-tight",children:"PiPER | TeleopXR"#' "$DIST/_next/static/chunks/f94cdb82fb49489e.js"
```

`requirements.lock` 固定了运行环境的依赖版本。`requirements.txt` 列出直接依赖和兼容范围。以下遥操命令都在 `teleop/` 目录执行，启动脚本直接使用这里的 `.venv`。

**不需要头显或机械臂**，先生成仅供本机测试的证书，再运行模拟测试。

```bash
./cert.sh 127.0.0.1
.venv/bin/python -B -m unittest discover
.venv/bin/python -B smoke_sim.py
```

最后出现 `TLS, URDF, WSS` 和 `clean exit OK` 等提示，说明本机 HTTPS、模型、手柄模拟输入和终端按键链路跑通。这里没有验证实物接线。

<a id="pico"></a>
## 2. 连接 PICO，先在模拟里练习

电脑和头显接入同一个可信局域网。用 `ip -br -4 addr` 查电脑能被头显访问的 IPv4，在 PICO 的 Wi-Fi 详情中查头显 IPv4。下面几段命令请在**同一个 Bash 终端**顺序执行。重新开终端需重新设置变量。

```bash
ip -br -4 addr
read -rp '电脑局域网 IPv4 > ' HOST
read -rp 'PICO 局域网 IPv4 > ' PICO
WEB=(--host "$HOST" --pico-ip "$PICO" --port 4444)
./cert.sh "$HOST"
printf '在 PICO 浏览器打开 https://%s:4444/\n' "$HOST"
./start.sh simulate "${WEB[@]}"
```

1. 在头显浏览器打开终端打印的 **`https://电脑IPv4:4444/`**。只保留一个遥操标签页。这个地址里的 IP 属于电脑。示例显式指定 `4444`，省略 `--port` 时程序默认用 `4443`。
2. 在可信网络核对本机生成的自签名证书和终端显示的指纹，再允许浏览器进入 XR 并使用手柄。电脑 IP 改变时重新生成证书。不要分享 `.tls/` 下的私钥。
3. 保持佩戴，看到终端显示手柄 `2/2` 且帧数持续增长。松开两手全部按键，在电脑遥操终端单按英文 **E**。等到 `active` 后握住一侧中指握键，小幅前移、上移和旋转，核对模型对应侧及方向。
4. 松开握键。按电脑 **Q** 退出模拟，再进行下一步。切换模式后要在头显刷新页面并重新进入 XR。

<a id="preview"></a>
## 3. 检查 CAN 和只读预览

适用于**水平、等高、左右并排**的双臂。以下示例中，左臂接 `can1`、右臂接 `can0`，基座中心距 53.5 cm，朝向一致。请先沿线核对每只适配器连接的机械臂，再用实测数据修改 `ARMS`。接口编号无法证明左右关系。

```bash
ip -details link show type can
for dev in /sys/class/net/can*; do echo "$dev"; readlink -f "$dev/device"; done
ARMS=(--left-can can1 --right-can can0 --separation 0.535 --left-yaw 0 --right-yaw 0)
```

`--separation` 的单位为米，两个 `yaw` 的单位为度。若接口已是 `UP` 且速率正确，直接检查反馈。若显示 `DOWN`，请先确认适配器已识别、设备空闲、控制器配置为 1 Mbit/s，再仅对未启动的对应接口执行下面的命令。

```bash
sudo ip link set can1 up type can bitrate 1000000
sudo ip link set can0 up type can bitrate 1000000
ip -details -statistics link show type can
```

```bash
./start.sh check "${ARMS[@]}"
```

检查左右接口、六个关节角、爪宽、使能数及末端反馈与正运动学的差值。若提示接管受阻，先排查提示中的原因。`check` 结束后再运行只读预览。

```bash
./start.sh preview "${WEB[@]}" "${ARMS[@]}"
```

头显重新进入 XR。`preview` 无须按 E，握住中指握键可预览目标，食指可预览夹爪，右 A 恢复实测姿态。确认映射正确后按 Q 退出。**预览中的右 A 与真机中的右 A 功能不同。**

<a id="real"></a>
## 4. 真机操作

> [!IMPORTANT]
> 首次接管前确认两臂在可靠支撑下，预计运动路径内没有人和障碍物，急停可用。使能、从示教切换为 CAN、回零都可能引起运动。程序启动会读取控制器行程，握住并移动后，越界的关节可能向最近边界移动。

先只试机械臂，关闭夹爪指令。在电脑交互终端运行以下命令。

```bash
./start.sh real "${WEB[@]}" "${ARMS[@]}" --speed 20 --arms-only
```

1. 核对屏幕上的左右接口、间距、角度、速度和夹爪状态。确认现场条件后输入小写 `real` 并回车。
2. 在 PICO 再次进入 XR，确保手柄 `2/2`、帧数持续增长、双臂反馈稳定。保持两手全松，在遥操终端单按 **E**。切换、使能期间继续松键，看到 `active` 后再握持。单人操作请提前把键盘放在佩戴头显时能触及的位置，抬起头显可能使 XR 停止送帧。
3. 一次只试一侧。先短距离移动手柄，松开握键后确认机械臂响应。`--speed` 指 MOVE J 速度百分比，范围 1–40，默认 20。倍率由右 B 控制。
4. 双臂测试通过后，按 P 暂停、Q 退出。确认夹爪附近无人、无障碍后，用下方完整命令重新启动并重复接管步骤。不要同时运行两份 `real`。

```bash
./start.sh real "${WEB[@]}" "${ARMS[@]}" --speed 20
```

| 按 E 时的设备状态 | 程序行为 |
| --- | --- |
| 双臂都已失能，反馈正常 | 请求使能，等待反馈确认 |
| 两臂均已使能，示教记录均已结束 | 请求切换到 CAN。正在示教时先按设备说明结束示教 |
| 两臂均在 CAN MOVE J、均为 6/6 使能且到位 | 连续停稳且监听不到其他控制指令满 2 秒后可直接接管 |
| 单臂部分使能、模式不一致、反馈异常或检测到其他控制 | 根据终端提示排查，先确认控制权和设备状态 |

<a id="keys"></a>
## 5. 按键速查和结束操作

| 输入 | `simulate` 或 `real` 的操作 |
| --- | --- |
| 电脑 **E** | 开启或确认恢复跟随。先松开所有手柄按键 |
| 对应手柄中指握键 | 按住后按相对位姿跟随，松开停止该侧跟随。可移回舒适手位再握住 |
| 对应手柄食指扳机 | 第一次按下接管对应夹爪并全开，松开全合。独立于握键，`--arms-only` 时关闭 |
| 右 **B** | 在 0.5× 和 1× 之间切换双臂位移、旋转倍率，默认 0.5× |
| 右 **A** | 先松开所有键，再单独持续按 A 满 0.5 秒。两台臂各六个关节向 0° 运动，保持按住才继续，松开即停发。回零不向夹爪发指令 |
| 电脑 **P** / **Q** | 暂停跟随 / 退出进程。两者都保留电机使能状态 |
| 电脑 **D** 再 **Y** | 真机模式下，先可靠支撑两臂，按 D 后在 5 秒内单按 Y 请求失能，其他键取消 |

**准备失能时要留在遥操终端。** 先松开手柄，按 P，确认双臂已获得支撑，再按 D、Y，核对两边均显示 `0/6` 后按 Q。程序只能对自己已接管的部分请求失能。若反馈缺失或尚未接管，请按设备手册处理，不要凭进程是否退出判断电机状态。

## 6. 录制一条轨迹

保持遥操终端运行，在另一个终端进入仓库的 `recorder/`，先完成 [录制环境安装、相机绑定与模拟试录](recorder/README.md)。之后每次运行一条命令。

```bash
./record.sh --output "../recordings/insert_001" --task Insert
```

出现“正在录制”后开始任务。结束时只在**录制终端**按一次 **Ctrl+C**，等到“已保存，程序退出”。复位和摆放工件后换目录名再次运行。录制不占用手柄按键。默认保存两路腕部 RGB、双臂反馈和总线上可见的指令。第三视角需单独采集。

## 7. 常见问题

| 现象 | 优先检查 |
| --- | --- |
| `Permission denied` 或找不到 `.venv/bin/python` | 确认已执行第 1 节的 `chmod`，并在对应程序的目录单独建立虚拟环境 |
| 网页打不开或 403 | 核对站点的电脑 IP、端口、证书和 Wi-Fi。`--pico-ip` 只放行指定头显，其他客户端访问会被拒绝 |
| Wi-Fi 正常但面板显示等待输入 | 保持佩戴，关闭重复标签页，回到前台重新进入 XR。观察手柄帧数是否在增长，网络连通不代表有新的 XR 帧 |
| 显示 `holding` | 松开两手，等待输入恢复和反馈稳定约 0.3 秒，提示就绪后重新握持 |
| 显示 `locked` 或按 E 无响应 | 看面板原因、检查 CAN 和其他控制程序，确认终端焦点正确，排障后全松键再单按 E。可用 `tail -n 30 logs/real.jsonl` 查看最近事件 |
| CAN 无反馈或 `BUS-OFF` | 停止接管。检查供电、接线、接口映射和速率。USB 重新连接后重新核实左右关系并运行 `check` |

## 代码与参考

- [teleop/](teleop/) 包含 XR 接收、双臂运动学、手柄映射、CAN 控制和模拟测试。`home_check.py` 仅为固定示例布局的只读估算工具，不执行回零。
- [recorder/](recorder/) 包含 V4L2 双腕采集、CAN 监听、30 Hz 时间对齐、录制校验和测试。相机配置、证书、日志和数据保留在本机。
- PICO 接入参考 [Teleoperation-openarm 的 phase5_pico](https://github.com/SENSIA814/Teleoperation-openarm/tree/ece2b9b/phase5_pico)。硬件接口可查阅 [PiPER SDK V3](https://github.com/agilexrobotics/piper_sdk/blob/master/assets/V3/INTERFACE_V3.MD) 和 [Linux SocketCAN](https://docs.kernel.org/networking/can.html)。
