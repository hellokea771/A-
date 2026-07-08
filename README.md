# Lightweight A* Planner

一个用于教学和快速验证的轻量级 ROS 2 C++ A* 路径规划示例。

本项目读取 `PGM + YAML` 格式的二维栅格地图，将地图转换为 `OccupancyGrid`，再根据机器人半径和膨胀半径生成 `costmap`，最后通过 RViz 的交互工具设置起点和终点，使用 A* 算法规划路径并发布 `nav_msgs/msg/Path`。


## 功能特性

- 读取 ROS 常见的 `map.yaml + map.pgm` 地图文件；
- 发布原始地图 `/map`；
- 将 PGM 地图转换为膨胀后的 `/costmap`；
- 支持 RViz 中使用 `2D Pose Estimate` 设置起点；
- 支持 RViz 中使用 `2D Goal Pose` 设置目标点；
- 使用 C++ 实现 A* 路径搜索；
- 发布规划结果 `/plan`；
- 在 RViz 中显示地图、costmap、起终点和路径；
- 支持调整膨胀半径、机器人半径、是否允许斜向搜索等参数。

## 环境要求

推荐环境：

- Ubuntu 22.04
- ROS 2 Humble
- C++17
- RViz2

依赖 ROS 2 包：

- `rclcpp`
- `nav_msgs`
- `geometry_msgs`
- `visualization_msgs`
- `rviz2`

## 项目结构

```text
A*/
├── README.md
├── map.pgm
├── map.yaml
└── src/
    └── lightweight_astar_planner/
        ├── CMakeLists.txt
        ├── package.xml
        ├── launch/
        │   └── astar_planner.launch.py
        ├── rviz/
        │   └── astar_planner.rviz
        └── src/
            └── astar_planner_node.cpp
```

说明：

- `map.pgm`：二维栅格地图图像；
- `map.yaml`：地图分辨率、原点、占用阈值等配置；
- `astar_planner_node.cpp`：地图读取、costmap 生成、A* 规划主逻辑；
- `astar_planner.launch.py`：启动规划节点和 RViz；
- `astar_planner.rviz`：RViz 显示配置。

## 快速开始

注意：当前目录名是 `A*`，命令行中建议加引号，避免 `*` 被 shell 当成通配符。

### 1. 编译

```bash
cd '/home/li/A*'
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

### 2. 启动

```bash
ros2 launch lightweight_astar_planner astar_planner.launch.py
```

启动后会同时运行：

- `lightweight_astar_planner` 规划节点；
- `rviz2` 可视化界面。

### 3. RViz 操作

在 RViz 中：

1. 确认 `Fixed Frame` 为 `map`；
2. 点击工具栏中的 `2D Pose Estimate`；
3. 在地图空闲区域点击并拖动，设置起点；
4. 点击工具栏中的 `2D Goal Pose`；
5. 在地图空闲区域点击并拖动，设置目标点；
6. 观察绿色路径 `/plan` 是否生成。

如果起点或终点位于障碍物、未知区域或膨胀后的不可通行区域，规划会失败。

## 算法说明

### 1. 地图读取

节点读取 `map.yaml` 中的地图配置：

```yaml
image: map.pgm
resolution: 0.05
origin: [-14.6, -8.04, 0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.25
```

其中：

- `image`：PGM 地图文件；
- `resolution`：每个栅格代表的实际距离，单位为米；
- `origin`：地图左下角在 `map` 坐标系下的位置；
- `occupied_thresh`：超过该阈值认为是障碍；
- `free_thresh`：低于该阈值认为是空闲。

PGM 像素会被转换为 `OccupancyGrid`：

```text
0    空闲
100  占用
-1   未知
```

### 2. Costmap 生成

原始地图只表示障碍物本身，但真实机器人有尺寸，不能贴着障碍物走。

因此节点会根据：

- `robot_radius`
- `inflation_radius`

对障碍物进行膨胀，生成 `/costmap`。

在 costmap 中：

```text
100  不可通行
1~99 膨胀区域，代价随距离障碍物变远而降低
0    空闲区域
```

A* 搜索时会避开不可通行区域，并倾向于选择代价更低的区域。

### 3. A* 路径搜索

A* 的核心评价函数是：

```text
f = g + h
```

其中：

- `g`：从起点到当前点的累计代价；
- `h`：当前点到目标点的启发式估计距离；
- `f`：综合代价。

本项目中的搜索代价包含：

```text
移动代价 + costmap 代价
```

因此路径不只是几何距离短，也会尽量远离高代价区域。

## ROS 接口

### 发布的话题

| Topic | 类型 | 说明 |
|---|---|---|
| `/map` | `nav_msgs/msg/OccupancyGrid` | 原始二维栅格地图 |
| `/costmap` | `nav_msgs/msg/OccupancyGrid` | 膨胀后的代价地图 |
| `/plan` | `nav_msgs/msg/Path` | A* 输出路径 |
| `/astar_start_goal` | `visualization_msgs/msg/Marker` | 起点和终点可视化 |

### 订阅的话题

| Topic | 类型 | 说明 |
|---|---|---|
| `/initialpose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | RViz `2D Pose Estimate` 设置的起点 |
| `/goal_pose` | `geometry_msgs/msg/PoseStamped` | RViz `2D Goal Pose` 设置的目标点 |
| `/move_base_simple/goal` | `geometry_msgs/msg/PoseStamped` | 兼容部分 RViz goal 工具 |

## 参数说明

可以通过 launch 参数修改运行行为。

| 参数 | 默认值 | 说明 |
|---|---:|---|
| `map_yaml` | `/home/li/A*/map.yaml` | 地图 YAML 文件路径 |
| `inflation_radius` | `0.30` | 障碍物膨胀半径，单位米 |
| `robot_radius` | `0.20` | 机器人半径，单位米 |
| `allow_diagonal` | `true` | 是否允许 A* 斜向移动 |
| `allow_unknown` | `false` | 是否允许经过未知区域 |
| `cost_weight` | `2.0` | costmap 代价在搜索中的权重 |
| `publish_period` | `1.0` | 地图周期发布间隔，单位秒 |

示例：调整膨胀半径。

```bash
ros2 launch lightweight_astar_planner astar_planner.launch.py inflation_radius:=0.40
```

示例：禁止斜向移动。

```bash
ros2 launch lightweight_astar_planner astar_planner.launch.py allow_diagonal:=false
```

示例：使用其他地图。

```bash
ros2 launch lightweight_astar_planner astar_planner.launch.py map_yaml:=/path/to/map.yaml
```

## 常用调试命令

查看节点：

```bash
ros2 node list
ros2 node info /lightweight_astar_planner
```

查看话题：

```bash
ros2 topic list
ros2 topic info /map
ros2 topic info /costmap
ros2 topic info /plan
```

查看地图是否发布：

```bash
ros2 topic echo /map --once
```

查看路径输出：

```bash
ros2 topic echo /plan --once
```

查看 launch 参数：

```bash
ros2 launch lightweight_astar_planner astar_planner.launch.py --show-args
```

## 常见问题

### 1. RViz 中不显示地图

优先检查：

- `Fixed Frame` 是否为 `map`；
- `/map` 是否存在；
- 是否已经 `source install/setup.bash`；
- launch 是否正常启动。

可以执行：

```bash
ros2 topic echo /map --once
```

### 2. 设置起点和目标点后没有路径

常见原因：

- 起点在障碍物或膨胀区；
- 目标点在障碍物或膨胀区；
- 起点或目标点在地图外；
- 膨胀半径太大，通道被封死；
- 地图中未知区域被设置为不可通行。

可以尝试：

```bash
ros2 launch lightweight_astar_planner astar_planner.launch.py inflation_radius:=0.15
```

### 3. 路径贴近障碍物

可能是膨胀半径过小，或者 `cost_weight` 太低。

可以尝试增大：

```bash
inflation_radius:=0.40
cost_weight:=5.0
```

### 4. 路径绕得太远

可能是膨胀半径过大，或者 costmap 代价权重太高。

可以尝试减小：

```bash
inflation_radius:=0.20
cost_weight:=1.0
```

## 教学建议

这个项目适合用于讲解第四天课程中的以下内容：

- PGM/YAML 地图格式；
- OccupancyGrid；
- costmap 与障碍物膨胀；
- A* 中 `g`、`h`、`f` 的含义；
- 起点、终点和地图坐标系；
- RViz 中如何观察路径规划结果；
- 规划失败时如何排查。

建议课堂练习：

1. 修改 `inflation_radius`，观察路径变化；
2. 修改 `allow_diagonal`，观察路径是否更折线；
3. 把目标点放到障碍物区域，观察规划失败现象；
4. 对比 `/map` 和 `/costmap`，理解膨胀层的作用。

## 当前限制

这是一个教学版路径规划器，故意保持简单。

当前没有实现：

- 路径平滑；
- 动态障碍物更新；
- 局部规划；
- 机器人运动学约束；
- 与真实底盘控制对接；
- 完整 Nav2 生命周期管理。

如果要用于真实机器人，需要继续增加路径平滑、碰撞检查、控制器接口和动态障碍处理。


