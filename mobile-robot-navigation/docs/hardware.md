# 实车接入与运行

支持 ROS 1 的差速底盘。位姿为 `geometry_msgs/PoseStamped`，速度为 `geometry_msgs/Twist`，控制量写入 `Linear.X` 和 `Angular.Z`。仅提供里程计或 ROS 2 接口的设备需要先适配消息和坐标系。

## 1. 创建私有配置

将 [robot.example.json](../config/robot.example.json) 复制到同目录的 `robot.local.json`。也可在 MATLAB 的 `matlab` 目录执行以下命令，已存在的本机文件会保留。

```matlab
folder = fullfile('..','config');
file = fullfile(folder,'robot.local.json');
if ~isfile(file)
    copyfile(fullfile(folder,'robot.example.json'),file);
end
edit(file)
```

模板中的空字符串、空坐标和 null 待填写。先保持 `enableMotion` 为 `false`。不要将本机参数写入模板。Git 忽略本机配置及 `outputs/`，手动上传时也应排除它们。

| 字段 | 填写方法 |
| --- | --- |
| `robotName` | 本机用来核对设备的唯一名称，字母、数字、下划线或短横线。该名称不会自动拼接话题 |
| `master`、`localIP` | ROS master 的完整 HTTP 地址（含端口）、与底盘互通的本机网卡 IPv4 |
| `poseTopic`、`cmdTopic` | 同一台车的两个绝对话题，以 / 开头，保留大小写 |
| `start`、`goal` | 车心起终点，各为 [x, y]，单位 m |
| `initialHeadingDeg` | 起点航向，单位度，沿 +x 为 0°，向 +y 旋转为正 |
| `bounds` | 允许通行的外矩形 [xmin, ymin, xmax, ymax]，单位 m |
| `excludedRect` | 内部禁行矩形，格式同上，无禁区时为 [] |
| `obstacleCenters` | 障碍物中心的二维数组，每行一个 [x, y]，确实无障碍时才留 [] |
| `obstacleSize` | 所有轴对齐矩形的统一尺寸 [沿 x 边长, 沿 y 边长]，单位 m |
| `forkIndex` | 0 使用普通 Theta\*。双通道布局下填分隔两条通道的障碍物序号，从 1 开始 |
| `radius` | 包含附件在内的车体外接圆半径，单位 m |
| `cruise`、`maxV`、`maxW`、`accel` | 巡航速度、最大线速度、最大角速度、参考切向加速度，单位分别为 m/s、m/s、rad/s、m/s² |
| `enableMotion` | 布尔值。仅在准备好实车操作后设为 true |

地图显示为上方 +x、左方 +y。程序直接使用定位话题中的车心位置与四元数航向，不做 TF 变换或标记偏置补偿。定位原点、车体中心和车头方向需先标定。当前双通道策略按 x=y 搜索分叉两侧的可通行中点，适合跨越该对角线的示例型地图。普通房间可先用 `forkIndex=0`。

## 2. 预演并核对位姿

以 MATLAB 的 `matlab` 目录为工作目录。先填好地图、半径和运动参数，再运行下行命令。此步骤不使用网络。

```matlab
preview = TrajPlanner('local');
```

检查输出图中的范围、禁区、每个障碍物和参考路线。控制器要求巡航速度不大于线速度上限，线速度上限不超过 0.30 m/s，角速度上限不超过 1.50 rad/s。根据设备和现场条件设置更低的实际限值。

填写连接参数，保持底盘静止，在没有其他活动 ROS 全局节点的 MATLAB 会话中运行只读检查。

```matlab
pose = TrajPlanner('check');
```

将返回的 [x, y, yaw] 与实际位置和航向核对，返回的角度单位为弧度。连接会在函数退出时释放。设备名用于人工确认，程序无法从名称证明两个话题一定绑定同一底盘。

## 3. 选择一次实车任务

确保控制权独占、场地清空、现场可独立停车。核对定位更新频率和速度话题后，在本机配置里将 `enableMotion` 设为 `true`。每次选一个入口运行。

| 命令 | 用途 |
| --- | --- |
| `TrajPlanner('robot')` | 规划并跟踪平滑时间轨迹 |
| `PathPlanner('robot')` | 按离散路径逐点跟踪 |
| `PointDemo('robot')` | 直接前往目标，整条直线必须满足净空要求 |

三个入口都可用第二个参数临时指定 [x, y] 目标，起点校验仍然生效。实测位置与配置起点相距应小于 0.10 m，初始航向偏差应小于 30°。实车入口会根据当前位姿重新预演。核对图中设备、目标、路线及命令行话题后，根据提示输入 `GO`、一个空格和完整设备名。直接回车取消。

运行中可用图窗的停止按钮请求停车。控制循环会检查位姿时间戳、位姿跳变、偏离参考路径、无响应和障碍净空。网络中断时零速命令可能无法送达，请按设备现场流程停车。结束后关闭本机运动开关。

## 4. 看记录

每轮数据保存在 `outputs/hardware/`。先检查结束原因，再查看 `tracking.csv` 的三个不同指标。

- `path_error_m` 为车心到整条参考折线的最近距离。
- `ref_error_m` 为车心到当前跟踪目标的距离。时间轨迹模式下可以观察跟踪滞后。
- `goal_error_m` 为车心到最终目标的距离。

`v_mps`、`w_radps` 是指令值。日志中的位置和航向来自定位反馈。存档会移除连接地址、话题、设备名称及本机路径，仍包含现场坐标和轨迹，请勿随代码一起公开。
