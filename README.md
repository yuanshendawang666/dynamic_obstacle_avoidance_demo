# StrideTogether — Dynamic Obstacle Avoidance Demo

A1 机器狗动态横穿演示：**激光发现前方被占用 → 停下等待 → 连续确认空闲 → 恢复导航到目标。**

当前已实现第一阶段代码和自动化检查；完整 A1 神经步态与移动障碍物的 Ubuntu 物理演示仍待运行验证。这里的移动物体是按脚本运动的箱子，不是人体模型。主动绕行、轨迹预测和人机协同尚未实现。

## 1. 在 Ubuntu 运行

沿用静态演示的 Python 虚拟环境、Menagerie A1 和 SimEnv 策略，不需要重新下载模型。默认会在 ~/Dog_demo/experiments/collaborative_semgauss/assets 下寻找资源，也可传 --a1 和 --policy。

```bash
cd ~/StrideTogether/dynamic_obstacle_avoidance_demo
source ~/Dog_demo/experiments/collaborative_semgauss/runtime/mujoco/bin/activate
export MUJOCO_GL=osmesa OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=2

python check_env.py
python -u run_dynamic_demo.py --output outputs/crossing_lr_v1
```

首次可用 git clone 获取此仓库；输出目录必须为空。成功会报告 success=true、phase=DONE，且非空场景必须实际记录过 WAIT_OBSTACLE 和 RESUME，不能只是错过横穿后跑到目标。

默认场景：机器狗从 (-2.25, 0) 走向 (2.25, 0)；一个 0.60 × 0.60 × 0.80 m 箱子在 x=0 处从 y=+1.4 向 -1.4 移动。第 8 仿真秒开始，以 0.30 m/s 走到中线，停留 8 秒，再移出通道。正 y 相对初始朝向为左侧。这个时间表只属于场景生成器，不传给控制器。

反方向和空场景对照：

```bash
python -u run_dynamic_demo.py --direction right-to-left --seed 19 --output outputs/crossing_rl_v1
python -u run_dynamic_demo.py --empty --output outputs/dynamic_empty_v1
```

--crossing-speed（0.15–0.50 m/s）、--crossing-start（0–60 s）、--crossing-hold（0–30 s）可调整场景。改变参数可能使机器人与障碍物错开；若未经历等待与恢复，非空演示判失败。默认任务上限为 120 仿真秒。seed 控制里程计噪声。

## 2. 生成视频

```bash
python render_demo.py --execution outputs/crossing_lr_v1
```

视频保存在 outputs/crossing_lr_v1/avoidance.mp4。画面会显示真实移动箱子和 WAIT_OBSTACLE/NAVIGATE 状态，右侧仍为传感器构建的地图。回放加载每帧保存的 mocap_pos，不能把运动箱子画成固定物体。

## 3. 控制与地图

- 场景用 MuJoCo mocap body 在每个 0.002 秒物理子步更新箱子位置。箱子参与环境激光与机器狗接触检查；首次碰撞即失败。
- 控制器只使用激光、带噪相对里程计、初始位姿和目标，不读取箱子坐标、名字、运动方向或未来时间表。
- 激光每 0.10 秒更新一次。机器人前方半宽 0.65 m 通道中，最近回波小于 1.10 m 时停车；超过 1.35 m 并连续空闲 1 秒后恢复。接近终点时，检测长度上限按当前剩余规划路线 + 0.44 m 机体余量缩短，但停车距离不低于 0.56 m，并保留停车/释放之间的滞回；不会因为目标直线距离很短而忽略仍需绕行的长路线。等待时线速度和角速度指令均为零，继续扫描与定位。
- 端点需在 0.16 m 网格附近连续出现 2 秒才进入长期占用地图和匹配；间隔超过 0.25 秒重新确认。所有原始回波仍参与即时限停，尚未稳定的物体不会被安全逻辑忽略。
- 自由空间射线会清除离开物体留下的占用。停留足够久的物体可能进入地图；这只是时序持久性过滤，不是物体级动态识别或完整动态 SLAM。
- 不扩大任务超时，不使用真值替代 SLAM。最终到达误差仍有独立真值评估。

## 4. 结果与检查

每次输出：config.json、mission.json、trace.csv、map.npz、replay.npz、plans.json、plan_failures.json。

mission.json 在静态指标基础上新增：

- wait_events / resume_events：进入等待与恢复次数。
- wait_seconds / wait_intervals：总等待时长及各次区间。
- maximum_wait_drift_m：等待时真实基座相对进入等待点的最大漂移，仅离线评估。
- minimum_planar_base_clearance_proxy_m：半径 0.44 m 基座圆到箱子矩形的平面间距代理，仅离线评估；不是全身网格的真实最小距离。
- dynamic_interaction_observed：是否经历过等待与恢复。

```bash
python -m unittest discover -s tests -v
cat outputs/crossing_lr_v1/mission.json
```

没有 MuJoCo 时物理接口测试会跳过。模型/射线/接触检查和运动学闭环测试不替代完整神经步态验证，详见 DYNAMIC_VALIDATION.md。

## 5. 静态基线与后续计划

静态源码仍可运行 run_demo.py；benchmark_static.py 仍只批测静态场景。静态说明见 [docs/STATIC_BASELINE.md](docs/STATIC_BASELINE.md)，静态验证来源见 [VALIDATION.md](VALIDATION.md)。动态结果不能套用静态 18/18 的结论。

独立静态仓库：https://github.com/yuanshendawang666/obstacle_avoidance_demo
后续计划见 [ROADMAP.md](ROADMAP.md)。许可证与外部资源来源见 LICENSE、THIRD_PARTY_NOTICES.md。

## v2：修复终点附近的墙体误触发等待

用户首次 A1 物理运行已在 9.3 秒停车、24.7 秒恢复，零接触；但 52.6 秒时在终点附近再次触发等待，最终超时。固定的长距离停车阈值没有考虑剩余行进长度。

v2 让长距离等待检测随剩余规划路线缩短，保留机体余量、0.56 m 近距离停车下限、连续 1 秒空闲确认和独立激光硬限停。没有修改 0.20 m 到达容差、0.25 m 真值验收或 120 秒超时。事件中新增当时的剩余路线与有效停车/释放距离，便于诊断。

保留第一次失败输出，复测用新目录：

```bash
python -u run_dynamic_demo.py --output outputs/crossing_lr_v2
```

v2 本地回归检查通过不等于 A1 动态物理运行已通过，详见 DYNAMIC_VALIDATION.md。
