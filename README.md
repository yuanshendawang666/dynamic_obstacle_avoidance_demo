# StrideTogether — Dynamic Obstacle Avoidance Demo

独立的 A1 动态避障演示仓库。

**当前状态：已初始化，动态障碍物功能尚未实现。** 当前源码继承静态绕障基线；运行 run_demo.py 仍是静态场景。原静态仓库继续独立维护。

## 基线

- 来源：https://github.com/yuanshendawang666/obstacle_avoidance_demo
- 基线提交：d1f38d679208ed1f90d477ec7be0ecbd1727d6e2
- 用户 Ubuntu MuJoCo 静态复测：6 个场景 × 3 个种子，18/18 成功，报告碰撞事件为 0。
- 本地算法及回归检查：30 项测试通过。
- 上述结果仅属于静态仿真。
- 静态使用说明：[docs/STATIC_BASELINE.md](docs/STATIC_BASELINE.md)；验证来源：[VALIDATION.md](VALIDATION.md)。

## 下一步

先实现单个障碍物横穿路线时的停止等待与离开后继续，再加入主动绕行。计划见 [ROADMAP.md](ROADMAP.md)。

沿用现有 Ubuntu MuJoCo/PyTorch 环境与外部 A1 模型、策略。模型、虚拟环境、视频与运行输出不提交到仓库。

静态基线测试命令：python -m unittest discover -s tests -v

许可证与外部依赖说明沿用 LICENSE、THIRD_PARTY_NOTICES.md。
