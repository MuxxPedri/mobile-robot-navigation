# 差速移动机器人导航 · MATLAB / ROS 1

## 项目介绍

本项目基于 MATLAB 和 ROS 1，实现差速移动机器人在已知静态地图中的自主导航。给定起点、终点和障碍物位置，程序先规划一条能容纳车身通过的路径，再将折线平滑为带有速度和时间信息的轨迹，最后根据机器人的实时位姿调整线速度和角速度，跟踪轨迹直至停车。

**无需实车即可在 MATLAB 中运行完整流程。** 仓库提供六种路径规划算法的仿真对比、RRT 路径平滑实验和差速车跟踪实验。结合轨迹图、误差曲线与控制指令，可以观察平滑权重如何影响转弯处的避障间距，以及控制器参数如何影响跟踪精度和行驶平稳性。

[快速开始](#快速开始) · [离线实验入口](#离线实验入口) · [实车接入说明](docs/hardware.md)

## 实车基线如何工作

**现场实车实验采用 Theta\* 作为全局路径规划基线**，通过 `TrajPlanner('robot')` 完成避障、轨迹平滑和闭环跟踪。

现场用 7 张 A4 纸标记静态障碍物，其中 4 号纸将中段分成 A、B 两条通道。机器人通过 ROS 1 读取动捕位姿，以实测车心为起点，在发车前完成选路。

1. **规划与选路**　[规划器](matlab/+ddnav/plan.m)按车身半径和安全余量膨胀障碍物，计算两条通道各自的可通行中点。对每个中点，分别用 [Theta\*](matlab/RoutePlanning/improved/theta_search.m) 规划从起点到中点、再从中点到终点的路径，选择两段折线总长较短的可行通道。
2. **平滑与限速**　固定起终点做二次平滑，逐段复核净空。若余量不足，就将平滑权重减半后重算。随后根据曲率和加减速约束生成带时间戳的参考轨迹。
3. **闭环跟踪**　[跟踪循环](matlab/+ddnav/follow.m)以 10 Hz 更新动捕位姿。[控制器](matlab/controller.m)结合参考速度前馈和虚拟点位置反馈，输出底盘线速度与角速度。现场基线取虚拟点距离 `l = 0.04 m`，反馈增益 `k = 2 s⁻¹`。

**一次现场实测**中，经 A 通道的规划折线长 3.45 m，经 B 通道长 2.37 m，程序选中 B。平滑权重从 0.002 回退到 0.001。该次运行用时 27.70 s，结束时车心距目标 1.20 cm。这些数值来自原现场记录，公开配置版尚未实车复测。

**公开版默认离线运行。** 内置示例保留双通道布局。实机[配置模板](config/robot.example.json)默认关闭运动，`forkIndex = 0` 时使用普通 Theta\*。若要在自己的场地复现双通道选路，请按[实车接入说明](docs/hardware.md)填写本机连接信息、地图和分叉障碍物编号。

## 快速开始

在 MATLAB 中打开仓库根目录。以下命令只使用示例地图，不启动 ROS。

```matlab
cd matlab
baseline = TrajPlanner();
disp(baseline.status)
disp(baseline.directory)
```

打开输出目录中的 `tracking.png` 查看路径、误差和控制量。换一个目标点可比较两条通道的选择。

```matlab
alternate = TrajPlanner('preview', [1.70 2.30]);
```

开发环境为 MATLAB R2025b，源文件采用 UTF-8。实车模式使用 ROS Toolbox 和 ROS 1。原版 RRT 的地图显示使用 `imshow`，如缺少该函数请核对 Image Processing Toolbox。图表需要支持中文的字体。

## 离线实验入口

下表中的目录均相对于仓库根目录。切到对应目录，按需运行单项。独立仿真脚本可能清理当前工作区，运行前请保存需要保留的变量。

| 当前目录 | MATLAB 命令 | 观察内容 |
| --- | --- | --- |
| `matlab` | `PointDemo()` | 直线点到点控制，检查整段净空 |
| `matlab` | `PathPlanner()` | Theta\* 规划与逐点跟踪 |
| `matlab` | `TrajPlanner()` | 实车基线的离线预演，含 Theta\* 规划、平滑、时间参数化与闭环跟踪 |
| `matlab` | `sim_control` | 差速车直线跟踪动画与速度曲线 |
| `matlab` | `run_experiments` | 对比初始航向、虚拟点距离和增益 |
| `matlab` | `sim_traj_opt` | 折线与平滑轨迹同步播放 |
| `matlab` | `run_traj_experiments` | 扫描 λ、dt 并优化 RRT 路径 |
| `matlab/RoutePlanning/A_star` | `rng(1); main` | 原版 A\* |
| `matlab/RoutePlanning/RRT` | `rng(1); RRT` | 原版 RRT 生长过程 |
| `matlab/RoutePlanning/improved` | `run_comparison` | 两组规划器各三种算法，统计十个随机种子 |

### 仿真对比与 RRT 路径优化

`run_comparison` 分两组比较六种规划算法。栅格组包含 A\*、改进 A\* 和 Theta\*，采样组包含 RRT、带目标偏置与路径剪枝的 RRT 和 RRT\*。下图展示两组在各自地图上的仿真结果。

![同一随机地图上 A*、改进 A* 和 Theta* 的路径对比](docs/images/astar_result.png)

![RRT、目标偏置与剪枝、RRT* 的规划对比](docs/images/rrt_result.png)

在这张 800 × 800 像素示例地图上，固定随机种子后获得的原始 RRT 路径长约 1232.92 像素。加密采样、平滑并复核整段净空后，路径长度约为 1071.14 像素。像素距离只用于该地图的算法对照。

![RRT 路径在两个转弯位置的优化前后对照](docs/images/rrt_optimization.png)

### 跟踪与参数

[直线跟踪示例图](docs/images/heading_45.png)显示初始航向 45° 时的轨迹、横向误差与底盘命令。以上图片来自既有离线实验。独立直线实验默认关闭前馈，完整轨迹跟踪默认开启前馈。

| 参数 | 完整轨迹示例 | 含义 |
| --- | --- | --- |
| `l`、`k` | 0.04 m、2 s⁻¹ | 虚拟点距离与位置反馈增益 |
| `lambda` | 0.002 | 起始平滑权重，净空不足时逐次减半 |
| `dt` | 0.02 s | 平滑计算的时间参数，细化后使用 dt/4 |
| `period` | 0.10 s | 闭环控制周期 |
| `planPad / smoothPad / stopPad` | 0.11 / 0.09 / 0.05 m | 在车体半径之外分别预留的规划、平滑复核和运行保护距离 |

[示例参数](matlab/+ddnav/defaults.m)集中在 `+ddnav` 包内。独立仿真使用各脚本开头的参数。调参时每次只改一个变量，记录平滑后实际采用的权重。

## 实车与本地配置

复现实车基线时使用 **`TrajPlanner`**。`PathPlanner` 同样采用 Theta\*，直接逐点跟踪规划折线，供比较平滑与时间参数化的效果。`PointDemo` 用于直线点到点控制。三个入口共用以下模式，要求差速底盘可用外接圆近似，绝对位姿与静态地图采用同一坐标系。

| 模式 | 输入 | 行为 |
| --- | --- | --- |
| `preview` 或无参数 | 内置示例 | 离线预演，不读取本机配置 |
| `local` | 本机几何与运动参数 | 按实际地图离线预演，不连接 ROS |
| `check` | 本机配置与 ROS 1 | 订阅位姿，不创建速度发布器 |
| `robot` | 本机配置与 ROS 1 | 核对实测起点，预演通过并经操作者确认后运行 |

从 [配置模板](config/robot.example.json) 复制一份 `config/robot.local.json`，按[实车接入说明](docs/hardware.md)填写。运动开关默认关闭。程序依赖预先标定的静态地图，无法感知临时进入场地的人或障碍物。

## 输出和检查

- `outputs/preview/` 与 `outputs/hardware/` 按时间分目录，包含轨迹图、逐周期数据、参考路径和 MATLAB 存档。存在分叉时另存 `branches.csv`。
- `outputs/planning/`、`outputs/control/`、`outputs/trajectory/` 保存批量实验的图表或指标，重复运行会覆盖同名输出。
- 在 `matlab` 下运行 `test_config` 可检查模板、配置校验与姿态转换。运行 `test_baseline` 可执行包含运动学仿真和模拟停止回调的离线测试。二者均不连接 ROS。

## 来源

项目包含课程提供的 MATLAB 框架与补充实现。A\* 目录保留 HKUST ELEC 5660 致谢以及部分辅助函数的 MathWorks 版权声明。RRT 脚本保留 Chaoqun Wang 的署名。各来源文件的原有声明见源码。
