# 单条轨迹录制

[返回遥操指南](../README.md) · [安装和试录](#setup) · [绑定设备](#devices) · [正式采集](#episode) · [数据与时间戳](#data)

**终端一运行遥操，终端二每次只录一条。** 录制进程只监听两路 CAN 并读取左右腕部 D405 彩色画面，不使能机械臂，也不接收 PICO 按键。第三视角和深度图不在默认录制文件中。

<a id="setup"></a>
## 1. 安装和模拟试录

在仓库根目录另开一个 Bash 终端。录制器使用独立虚拟环境和 Ubuntu 的 OpenCV、NumPy。以下命令只需首次安装时运行。更换系统或重新克隆后要重新编译 `native_rgb.so`。

```bash
cd recorder
sudo apt update
sudo apt install -y python3 python3-venv python3-numpy python3-opencv build-essential linux-libc-dev v4l-utils udev
/usr/bin/python3 -m venv --system-site-packages .venv
gcc -std=c11 -O2 -fPIC -shared -Wall -Wextra native_rgb.c -o native_rgb.so
chmod +x record.sh
.venv/bin/python -B -m unittest discover
```

无需接设备即可检查视频编码、写盘和对齐。每次 `mktemp` 都会创建新的测试目录。

```bash
DEMO=$(mktemp -d)
./record.sh --simulate --seconds 3 --task Insert --output "$DEMO/insert_001"
cat "$DEMO/insert_001/report.json"
```

等终端显示“已保存，程序退出”。确认 `report.json` 的 `saved` 为 `true`、`errors` 为空，`metadata.json` 的 `simulation` 为 `true`。模拟数据只用于测试。

<a id="devices"></a>
## 2. 绑定左右腕相机和 CAN

1. 先按[遥操指南第 3 节](../README.md#preview)确认双臂 CAN 接口可读、左右正确。接入两台 D405，关闭其他占用腕部相机的软件。
2. 在 `recorder/` 中执行以下命令，列出 D405 的 `serial`、`path`、`node` 和支持的宽度。`cp -n` 会保留已存在的配置。

```bash
.venv/bin/python -B -c 'import native, pprint; pprint.pp(native.inventory())'
cp -n cameras.example.json cameras.json
nano cameras.json
```

3. 按实际安装在 `cameras.json` 里填写两台相机的 `serial`，保留英文双引号。将 `buses.left` 和 `buses.right` 改成与遥操相同的接口。`view` 仅作标注。可在机械臂静止且安全时通过系统相机预览逐台核对左右画面，录制前关闭预览。
4. 用下面的命令核对匹配结果。两个 `node` 应当不同。程序优先采用两台都支持的 848×480、30 FPS，否则尝试 640×480、30 FPS。没有共同模式时启动失败。

```bash
.venv/bin/python -B - <<'PY'
import json, native
with open("cameras.json", encoding="utf-8") as f:
    cfg = json.load(f)
pair, width = native.select(native.inventory(), cfg)
for side, camera in pair.items():
    print(side, cfg["buses"][side], camera["node"], camera["binding"], width, "x 480")
PY
```

个别设备未上报序列号时，可保留已核实的 `serial`，在对应侧对象内加一个 `"path"` 字段，填入实际核对过的 USB `path`。仅在设备没有上报序列号时才允许按这个物理接口绑定。更换 USB 插口后必须重新核对。不要用易变的 `/dev/videoN` 代替序列号。

<a id="episode"></a>
## 3. 每次录制一条

先调整初始姿态并摆好工件。第二个终端在 `recorder/` 里运行以下命令。每次必须显式指定 `--output`，它指向这一条轨迹的目录，程序自动创建上级目录。

```bash
./record.sh --output "../recordings/insert_001" --task Insert
```

- **开始**。程序先检查两台相机和两路 CAN。等终端出现“正在录制”再开始动作。启动时缺少完整反馈会报错，尚未开始的片段不计作有效轨迹。
- **结束**。在录制终端按一次 **Ctrl+C**，等待视频校验、时间对齐和保存完成。也可加 `--seconds 15` 自动录制 15 秒。第一次请回看两段视频并核对 `report.json`，再开始批量采集。
- **标注**。编辑该条目录的 `labels.json`，补充实验类型、布局、停顿秒数、是否重试、是否成功和备注。`--task` 可选 `Insert`、`Transfer`、`Select`、`Flip`。
- **下一条**。复位后再次运行，把输出末尾改为 `insert_002`。如需选择其他配置可传入 `--config /path/to/cameras.json`。

**重录同名轨迹**时才加 `--overwrite`。旧轨迹和原有标注会在成功替换后被删除，请先留存需要的内容。

```bash
./record.sh --output "../recordings/insert_001" --task Insert --overwrite
```

重录先写入同级临时目录，通过程序校验后才交换目录。旧目录若含额外文件、链接或录制中被改动，程序会拒绝替换。失败时查看终端输出的重录路径。`--simulate` 不能覆盖实录数据。

<a id="data"></a>
## 4. 如何读取数据

| 每条轨迹中的文件 | 内容 |
| --- | --- |
| `left.avi`、`right.avi` | 双腕彩色 MJPEG 视频，按实际收到并编码的帧保存，不补图 |
| `left_frames.csv`、`right_frames.csv` | 视频帧索引 `index`、相机帧号 `frame_no`、各时间源、跳帧数、重复标志 |
| `raw_can.csv` | 两侧 CAN 原始观测，保留报文 ID、原始字节及时间戳。包含各反馈 ID 开始前最后一条读数作为初始状态 |
| `commands.csv` | 监听到的控制指令及时间戳。不能用它证明控制器已执行动作 |
| `alignment_30hz.csv` | 每个 30 Hz 时刻对应的左右视频帧索引、偏差、缺失、重复及复用标记 |
| `arms_30hz.csv` | 同一时间轴的双臂反馈和可见目标，含关节、末端、夹爪、电流和状态字段 |
| `metadata.json`、`labels.json` | 录制时段、时钟、相机与 CAN 配置，以及人工标注 |
| `report.json`、`warnings.jsonl` | 保存结果、有效配对时间差和反馈完整度。只有发生警告才生成 `warnings.jsonl` |

**对齐方法**。用 `t_ns` 关联两张 30 Hz 表，再按 `left_index`、`right_index` 分别读取两段视频中从 0 开始的帧。缺失时保留空值，避免直接把两个视频的第 N 帧当成同时采集。

- 时间基准是录制电脑的 `CLOCK_MONOTONIC` 纳秒。视频按最近帧匹配，容差约 ±16.67 ms。优先用 V4L2 单调时钟，异常时使用主机到达时间。`domain` 记录时间来源，`uvc_pts` 是设备原始计数，缺失时可为空。这里采用软件时间对齐，没有硬件同步保证。
- 机械臂每个报文 ID 取该时刻及之前最新的一条。字段组缺失或太旧时数据留空，检查 `*_missing` 和 `*_stale`。末端为各自基座坐标系中的法兰位姿，单位为米、弧度，四元数顺序为 `qx, qy, qz, qw`。
- `torque_est*_Nm` 由电机电流估算。夹爪宽度模式读 `gripper_width_m`，角度模式读 `gripper_angle_rad`。夹爪反馈 `0x2A8` 不提供夹爪电流，`effort` 保留原始值和 SDK 换算值。

## 5. 排查和第三视角

| 现象 | 操作 |
| --- | --- |
| 没有找到两台 D405 | 检查 `v4l2-ctl --list-devices`、相机占用、设备访问权限和序列号。重新插拔后复核绑定 |
| 无法加载 `native_rgb.so` | 在当前机器的 `recorder/` 目录重新编译 C 文件 |
| 启动时缺少机械臂反馈 | 核对 `cameras.json` 的 `buses` 与遥操参数、CAN 接口状态、供电及反馈 |
| 录制中少量丢帧或短时缺反馈 | 程序警告并继续保存其他数据。检查 `warnings.jsonl` 和 `report.json`，保存成功也可能存在缺失样本 |
| 拒绝覆盖 | 核对路径是否确实是要重录的那条，检查有没有手动添加其他文件。多条轨迹的父目录不能用作覆盖目标 |

可选的 [D435i 第三视角预览模板](preview_third.py.example) 仅在带桌面显示的电脑上显示 1280×720 RGB，不会把第三路写入轨迹。把模板复制为 `preview_third.py`，将 `YOUR_D435I_SERIAL` 替换成本机 D435i 的序列号。运行 `.venv/bin/python -B preview_third.py`，按 Q 或 Esc 关闭。
