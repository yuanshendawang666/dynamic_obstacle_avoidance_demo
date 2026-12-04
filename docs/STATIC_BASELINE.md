# StrideTogether · 机器狗二维 SLAM 绕障演示

一个独立的、可复现的 MuJoCo 演示：A1 从起点出发，通过模拟激光扫描和带误差的里程计估计位置、增量建图，使用 A* 规划绕过箱子的路线，执行预训练步态并到达目标点。

这是项目 G0 单机器人导航的研究原型。没有预设绕箱航点；箱子坐标只存在于场景生成与测试中，不传给建图或规划模块。

## 当前范围

- 单个静态箱子，平整地面，已知起点和目标的本地坐标；箱子位置、宽度可调。
- 模拟 360° 二维激光，240 条射线；每 0.2 仿真秒更新观测。
- 在 500Hz 物理子步积分底座速度，并用模拟 IMU 姿态增量确定转向；再叠加偏置和噪声作为模拟里程计；局部扫描到地图匹配修正位姿。
- 8cm 占据栅格，默认 0.60m 中心优选净空膨胀；A* 与线段检查禁止穿过膨胀障碍、斜切网格拐角。
- 尚未观测的网格允许规划经过，但附加代价；执行前方测距独立限停。因此本版本不提供“全路径已观测”的安全保证。
- 仿真真实位姿用于生成模拟传感器、离线误差统计和实际到达核验；不作为 SLAM 的持续定位输入。
- SLAM 没有回环、位姿图优化或三维建图；尚未接入 ROS2、MID-360、人体模型或实机控制。
- 仿真先保存轨迹和地图，视频在另一条命令中渲染，便于先判断任务结果。

## 文件结构

```text
run_demo.py             仿真任务入口、进度和结果记录
scene.py                房间、箱子、A1 模型及模拟激光
robot.py                A1 TorchScript 步态和关节 PD 控制
slam.py                 里程计预测与局部扫描匹配
navigation.py           激光栅格更新、A*、路径压缩与跟踪
check_env.py            模型、策略、测距和渲染的环境检查
render_demo.py          回放并生成视频、地图和预览图
run_demo.sh             Linux 启动脚本
requirements.txt       Python 依赖
tests/test_navigation.py 算法回归测试
THIRD_PARTY_NOTICES.md  复用来源和外部资产说明
```

## 1. 复制到 Ubuntu

在 Ubuntu 或 SSH 中先创建父目录：

```bash
mkdir -p ~/StrideTogether
```

在 Windows PowerShell 中执行（IP 以 Ubuntu 的 hostname -I 输出为准）：

```powershell
scp -r "D:\StrideTogether\obstacle_avoidance_demo" feng@192.168.221.129:~/StrideTogether/
```

然后在 Ubuntu：

```bash
cd ~/StrideTogether/obstacle_avoidance_demo
source ~/Dog_demo/experiments/collaborative_semgauss/runtime/mujoco/bin/activate
```

上面复用你已经安装并跑通取瓶演示的虚拟环境，不需要重新下载 PyTorch。

## 2. 复用已有模型与权重

默认自动查找：

```text
~/Dog_demo/experiments/collaborative_semgauss/assets/menagerie/unitree_a1/a1.xml
~/Dog_demo/experiments/collaborative_semgauss/assets/SimEnv/src/unitree_guide/logs/policy_act_inference_plane.pt
```

如果路径不同，可以显式设置（文件必须真实存在）：

```bash
export A1_XML="$HOME/Dog_demo/experiments/collaborative_semgauss/assets/menagerie/unitree_a1/a1.xml"
export A1_POLICY="$HOME/Dog_demo/experiments/collaborative_semgauss/assets/SimEnv/src/unitree_guide/logs/policy_act_inference_plane.pt"
```

或者给 run_demo.py / check_env.py 传 --a1 和 --policy。

使用此前已经校验过的资产版本：

- Menagerie: fb36886b3023db08c198264e1e9956ab202c3e3b 的 unitree_a1。
- SimEnv: a46d947b069f851493275e0b683cd796f570186c。
- 策略 SHA-256: e886847fe266e3c2f7c08825fceeaecfa75c7eac5f780b25b6d4dca173ff8bef。

程序会核验策略摘要和 act_inference 接口。其他版本的策略不能随意替换，因为观测顺序与动作尺度也必须匹配。

## 3. 检查环境

Ubuntu 22.04 / Python 3.10，复用已有 CPU 环境：

```bash
sudo apt install -y libosmesa6 libgl1 libglfw3
python -m pip install -r requirements.txt -i https://mirrors.aliyun.com/pypi/simple/
export MUJOCO_GL=osmesa
export OMP_NUM_THREADS=2
export OPENBLAS_NUM_THREADS=2
python check_env.py
```

check_env 会先站立，再执行 2 仿真秒的短距离行走，独立核对里程计积分与实际位移（误差须不超过 3cm），并检查激光与一帧渲染。看到 status: OK 后继续。

如从零创建环境，先安装 CPU 版 torch==2.5.1，再安装 requirements.txt：
```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install torch==2.5.1 --index-url https://download.pytorch.org/whl/cpu
python -m pip install -r requirements.txt
```

## 4. 运行 SLAM 绕障

```bash
bash run_demo.sh --output outputs/slam_box
```

或直接：

```bash
python -u run_demo.py --output outputs/slam_box
```

默认每 2 仿真秒输出一次进度，包含当前阶段、目标距离、扫描次数及实际运行时间。默认上限为 120 仿真秒；它不是 120 秒实际运行时间。

成功条件：估计位姿进入目标 0.20m 范围并保持 0.6s，实际位置通过 0.25m 的独立核验，且没有机器人与箱子/墙面的接触。

程序返回码：0 成功；1 任务失败；2 参数/资产错误；130 人工中断。成功与否以 mission.json 的 success 为准，不能只看视频。

为防止覆盖实验，指定输出目录必须为空；重复实验请换名字。省略 --output 会自动创建带时间戳的目录。

## 5. 生成视频

只有在仿真结束后执行：

```bash
python -u render_demo.py --execution outputs/slam_box --fps 8
```

软件渲染可能较慢，先使用 8fps。生成的视频是 1200×520，左侧为物理仿真，右侧为逐帧 SLAM 地图、当前规划路线、真实轨迹与估计轨迹。渲染不会重新执行步态推理。

结果文件：

| 文件 | 内容 |
| --- | --- |
| mission.json | 完成状态、碰撞记录、到达误差、SLAM/里程计 RMSE |
| config.json | 模型路径、场景参数和随机种子 |
| map.npz | 最终占据证据、观测掩码和地图坐标 |
| replay.npz | 逐帧关节状态、估计位姿、地图与规划路径 |
| trace.csv | 真实/估计/里程计轨迹与控制指令 |
| plans.json | 每次成功规划的路径和模式 |
| plan_failures.json | 每次规划失败的原因及起终点净空 |
| avoidance.mp4 | 回放视频 |
| overview.png / path_map.png | 最终预览图和地图 |
| render.json | 帧率、分辨率、渲染用时 |

在 Windows PowerShell 取回视频：

```powershell
scp feng@192.168.221.129:/home/feng/StrideTogether/obstacle_avoidance_demo/outputs/slam_box/avoidance.mp4 "D:\StrideTogether\obstacle_avoidance_demo\avoidance.mp4"
```

## 6. 改变箱子位置验证规划

每次输出使用不同目录：

```bash
python -u run_demo.py --obstacle-y 0.45 --output outputs/box_left
python -u run_demo.py --obstacle-y -0.45 --output outputs/box_right
python -u run_demo.py --no-obstacle --output outputs/no_box
```

不要仅用左右转向来判断算法成功：同时检查是否到达、是否发生接触、估计轨迹误差与扫描/规划记录。

可选实时窗口：

```bash
MUJOCO_GL=glfw python -u run_demo.py --viewer --output outputs/live
```

需要 Ubuntu 桌面和可用的 GLFW/OpenGL。VMware 中若图形窗口不可用，继续用默认 OSMesa 仿真与离线渲染。

## 7. 测试与验证边界

不需要机器人模型或 PyTorch即可运行算法测试（需要 NumPy 和 SciPy）：

```bash
python -m unittest discover -s tests -v
```

测试使用解析二维激光和运动学机器人，验证地图/规划/局部 SLAM 在空场景、居中箱子、偏移箱子中的闭环行为，并检查目标不可达、障碍膨胀、拐角穿越及前方限停。

算法测试通过不等于 MuJoCo 神经步态和物理接触已验证。请依次运行 check_env.py、run_demo.py，并检查真实接触统计。当前控制参数是沿已验证的 Dog_demo A1 控制接口建立的初始参数；首次完整仿真若失败，保留整个输出目录以便定位原因。

Windows 本机不需要安装 MuJoCo；可以在 Windows 编写、查看代码和播放结果，在 Ubuntu 虚拟机运行。

## v2：修复首次物理运行的规划超时

- 修正模拟里程计：原来的步后机体速度采样在首次物理运行中几乎没有累计出实际前进位移；现在积分物理子步的根关节速度，并使用模拟 IMU 姿态增量，SLAM 仍只接收相对增量。
- 环境检查新增短程行走及里程计一致性校验，避免只验证“能站立”。
- 优选净空默认 0.60m；若起点仅进入优选膨胀区，允许在已观测、至少 0.44m 硬净空且净空不降低的区域低速恢复。不会清空障碍、修改目标或使用真实坐标替代定位。
- 规划连续失败 10 仿真秒会携带明确原因退出；报告新增 P95/最大定位误差与 plan_failures.json。
- 复测使用新的输出目录，例如 outputs/slam_box_v2，保留首次失败结果。

## 静态绕障批量测试

在 Ubuntu 项目目录运行，使用与单次演示相同的 Python 虚拟环境：

```bash
source ~/Dog_demo/experiments/collaborative_semgauss/runtime/mujoco/bin/activate
cd ~/StrideTogether/obstacle_avoidance_demo
export MUJOCO_GL=osmesa OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=2
python -u benchmark_static.py --output outputs/static_suite_v1
```

默认 6 个场景，各用种子 7、19、42 运行一次，共 18 次。每次重建模型、地图和随机数发生器，顺序执行，不生成视频。每次上限 120 仿真秒、300 实际秒。先自动执行一次环境检查；检查失败会停止，所有任务保持待运行，不伪造导航失败。按之前单次 42 秒估计，整组约 10–20 分钟，失败或复杂场景可能更久。

|场景 ID|内容|箱子中心 y（m）|箱子完整宽度（m）|
|---|---|---:|---:|
|empty|空场景|—|—|
|center|箱子居中|0|0.96|
|left|箱子左偏|0.45|0.96|
|right|箱子右偏|-0.45|0.96|
|narrow|窄箱居中|0|0.60|
|wide|宽箱居中|0|1.30|

正 y 对应相对初始 +x 朝向的左侧；箱子 x 方向长度固定 0.84 m。速度 0.26 m/s、优选净空 0.60 m，其余导航算法和参数不变。三个种子改变虚拟里程计噪声；这只是初步重复性测试。

输出位于指定目录：

- `protocol.json`：场景、种子、参数、代码 SHA256 与环境版本。
- `runs.csv`：每次运行的成功/失败、碰撞事件与接触步数、路径、仿真/实际耗时、定位 RMSE、恢复次数和失败原因。
- `case_summary.csv`、`summary.json`、`summary.md`：逐场景及整体统计。
- `runs/<场景>/seed_<种子>/attempt_001/`：控制台日志；`execution/` 内保留原始 mission.json、轨迹、地图和可离线渲染的回放。

成功率以所有已尝试任务为分母，包括超时、程序崩溃和无效报告；待运行数单列。成功完成时间和成功路径长度只统计成功任务，全部尝试的时长、路径也另列；每个均值都有有效样本数和样本标准差，缺失数据留空。定位误差是相对仿真真值的每次运行位置 RMSE，再跨运行统计，不将各帧当成独立试验。三次重复的样本量较小，不代表真实机器狗可靠性。

碰撞次数按环境接触从无到有计一个事件；连续接触若干物理步只算一个事件。现有仿真首次碰撞即终止，因此它主要反映发生碰撞的任务数。恢复次数按进入 `RECOVER_CLEARANCE` 的次数计，不含普通重规划。

中断后使用完全相同的命令增加 `--resume`，跳过所有已记录结果（包括失败），继续待运行任务。代码、参数、种子或环境版本改变时拒绝混合续跑，改用新输出目录。硬中断留下的未完成尝试目录会保留，续跑会创建下一尝试目录；不会自动重试已有失败结果。不要同时向同一个输出目录启动两组任务。

```bash
python -u benchmark_static.py --output outputs/static_suite_v1 --resume
python benchmark_static.py --output outputs/static_suite_v1 --summarize-only
python benchmark_static.py --list
```

需要查看某次运行视频时，单独调用已有 render_demo.py，例如：

```bash
python render_demo.py --execution outputs/static_suite_v1/runs/center/seed_7/attempt_001/execution
```

运行结束后命令返回 0 表示所有任务成功，1 表示至少一个任务失败，2 表示环境或配置错误，130 表示用户中断。失败后仍会继续其余场景并保存统计。

## v3：静态批测后的低速停滞修复

static_suite_v1 的 18 次真实 MuJoCo 运行中，成功 13 次，碰撞 0 次；左偏 3 次、窄箱 seed 42 和宽箱 seed 42 均超时。日志显示仍有可行路径，但小前进指令下实际移动几乎为零。

- 中途路点附近不再将速度按距离无限压低；默认巡航指令最低取 0.22 m/s（不超过用户速度上限，并保留转向余弦缩放和大角度原地转向）。
- 净空恢复速度上限从 0.10 改为 0.22 m/s。0.22 是已有行走探针使用的指令值，仍须在新场景中复测。
- 中间路点接近阈值由 0.11 缩小为 0.04 m；经过路点后保留进度，直到下一次重规划，避免跳过短恢复段或反复回头追踪已通过路点。
- 目标容差、120 秒任务上限、地图膨胀、0.44 m 硬净空以及激光限停保持原值。
- run_demo.py 报告 implementation_version=3；新结果请写入 outputs/static_suite_v2，不要混入 v1。

使用相同 6 个场景与种子重新运行：

```bash
python -u benchmark_static.py --output outputs/static_suite_v2
```

本地新增回归测试使用 v1 记录的路径和姿态，以及明确标注的低速死区运动学替身。这些检查证明跟踪逻辑可避免对应停滞，不替代新一轮 MuJoCo 物理验证。当前不能宣称 v2 整组已成功。

## 已完成的静态验证

2026-12-04，Ubuntu MuJoCo 复测 static_suite_v2：六个场景、每场景种子 7/19/42，共 **18/18 成功，报告碰撞事件为 0**。各场景平均定位 RMSE 为 0.030–0.033 m，平均完成时间为 39.033–49.013 仿真秒。修复前为 13/18 成功。

用户已抽看左偏 seed 7 视频并反馈流畅。左偏场景平均仍有 4 次净空恢复。完整分场景结果与来源说明见 VALIDATION.md；这里的验证仅覆盖该静态仿真协议。前文 v3“等待复测”的状态已由本次结果更新。动态避障将在独立仓库开发。
