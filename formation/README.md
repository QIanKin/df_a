# 三机编队第一版

本模块针对已知静态地图中的三架同构无人机，实现集中式法向航点与共同分段时间优化。C++ 直接包含原仓库的 `poly_traj_utils.hpp` 和 `lbfgs.hpp`，复用 MINCO 与 L-BFGS。新增联合目标和水平法向参数化。

Python 读取 JSON 场景，按配置生成中心路线和三机引导点，调用 C++ 求解器，再检查输出轨迹。中心路线可由场景给定或由 A* 搜索，默认用动态规划为整条中心路线选择队形参数 β。

## 编译与运行

在 WSL Ubuntu 中进入仓库根目录。需要 CMake、C++14 编译器和 Eigen3。当前机器已有这些依赖。

```bash
cmake -S formation -B formation/build -DCMAKE_BUILD_TYPE=Release
cmake --build formation/build -j 2
python3 formation/run.py --scenario open --check-gradient
python3 formation/run.py --scenario wide --check-gradient
python3 formation/run.py --scenario narrow --check-gradient
python3 formation/run.py --scenario slalom --check-gradient
python3 formation/run.py --scenario low_wall --check-gradient
python3 formation/run.py --scenario narrow_step --check-gradient
python3 formation/run.py --scenario mixed_course --check-gradient
python3 formation/run.py --scenario original_forest --check-gradient
python3 formation/run.py --scenario forest_clearing --check-gradient
```

自动变形的运行目录为 `formation/results/<场景名>_auto/`。

| 文件 | 内容 |
|---|---|
| `preview.html` | 可独立打开的交互回放，支持暂停和拖动时间 |
| `paths.svg` | 俯视路径图 |
| `center_route.json` | 中心路线来源、航点、参考朝向、β 序列和动态规划耗时 |
| `polynomials.json` | 三机各段五次多项式的系数和持续时间 |
| `trajectory.csv` | 同一物理时刻的三机位置、速度、加速度及编队参考 |
| `metrics.json` | 数值验收结果 |
| `solver.json` | 求解状态、代价、耗时与函数评价次数 |
| `derivative_bounds.json` | 利用原多项式工具的驻点求根计算速度、加速度极值 |
| `scenario.json` | 本次配置副本 |

Python 场景工具使用标准库，可以直接使用系统 Python。ROS1 回放脚本还需要 Noetic 的 Python 消息与客户端库。

## 场景

三机起飞和结束高度 1 米，三角形边长 2 米，安全半径 0.25 米，要求中心间距至少 0.7 米，速度上限 2 米每秒，加速度上限 2 米每平方秒。

- `open` 为空旷环境，三角形共同前进。
- `wide` 的通道宽 3.4 米，保持三角形通过。
- `narrow` 的通道宽 1.4 米，提前由三角形转为纵队，通过后恢复。
- `slalom` 有四面墙组成两个左右错开的 1.4 米窄口。中心路线默认由 A* 生成，在两个窄口前根据净空选择收拢程度。

- `low_wall` 用两侧高墙夹住一面 0.85 米高的低墙。三机保持三角形，默认由三维 A* 搜索共同升降路线，越墙后降回 1 米。

- `narrow_step` 的两侧高墙形成 1.4 米宽、5 米长的通道，0.85 米高的低墙横跨通道中央。三维 A* 搜索共同升降路线，动态规划选择窄道中的队形。

- `mixed_course` 的中心起终点相距 42 米，九个盒体构成错位宽门、带低墙的窄道、悬空梁和第二处宽门低墙。三维 A* 决定升降，动态规划选择队形。

- `original_forest` 使用原仓库随机森林单机运行保存的 91,555 点快照。三机从中心 x=-18 米飞到 x=18 米，水平路线和共同高度由加权 A* 搜索，沿途根据净空收拢和展开。

- `forest_clearing` 从同一原始点云派生 12 × 10 米的林间空地。队伍在空地中段恢复三角形，进入下一片树林前再收拢。

点云场景需要 NumPy，现有 Noetic 容器已具备。原始点云以 `maps/forest_cloud.csv.gz` 固定保存并核验 SHA256。程序把每个采样点所在的 0.10 米体素作为占据体素，合并竖向相连体素。A* 使用保守距离场，后端和验收仍针对这些体素的实际盒体边界计算净距。RViz 显示同一组占据体素。`point_cloud.clearing` 可指定 [xmin, ymin, xmax, ymax]，加载时跳过中心在矩形内的竖向体素列，原始快照保持独立。

在 `scenarios/*.json` 中修改盒状墙体范围、运动上限和安全尺寸。每个盒子由 `[xmin,ymin,zmin,xmax,ymax,zmax]` 表示。

默认中心路线沿 x 轴从 -10 到 10 米。可用 `center_anchors` 指定一组 x 严格递增的 [x, y] 点。相邻点以五次曲线连接，编队朝向沿曲线水平切向旋转。

设置 `center_search` 后，A* 使用其中的起点、终点和横向搜索范围。搜索状态包括平面位置和朝向，搜索边沿 x 正方向前进，并以连续的水平切向连接。每条边采样检查队伍中心和固定模板的三架机位置，代价兼顾路线长度、朝向变化和障碍净距。自动模式下，场景的 `deform` 决定 A* 使用纵队模板还是三角形模板。实际 β 在中心路线确定后求解。

在同一地图上复现手工中心路线可用：

```bash
python3 formation/run.py --scenario slalom --manual-center --manual-deformation --check-gradient
```

手工对照输出到 `formation/results/slalom_manual/`。

## 自动队形安排

动态规划默认把 β 从 0 到 1 分为十等份，每相邻航点最多改变 0.3，起终点均要求三角形。候选状态按变形程度和切换幅度平方计分。从终点回溯得到每站的 β。场景可用 `deformation_search` 修改 `divisions`、`max_step`、`shape_weight`、`switch_weight` 和 `clearance_margin`。默认额外预留 0.06 米障碍和机间净距。

动态规划检查三机引导点与相邻引导点之间的同步直线过渡。固定中心路线无法安排安全队形时，程序报告无法到达的航点。通过这一步后仍需对 MINCO 生成的连续轨迹做验收。

使用 `--manual-deformation` 可运行旧版作对照，输出目录为 `formation/results/<场景名>/`。旧版每个 `deformation_windows` 条目依次指定开始收拢、完全收拢、开始恢复、恢复完成的中心 x 位置。

设置 `center_search.height_step` 后，A* 在位置和水平朝向之外搜索高度层，每条边可保持高度或升降一层。低墙场景采用 0.10 米高度步长，`height_bounds` 给出连续轨迹的验收上下限。A* 检查队伍中心和三架机在每条边上的净距，返回共同高度航点。MINCO 用共同分段时间生成连续轨迹。

原先 1.00 → 1.60 → 1.00 米的手工参考仍可对照。此时 `climb.window` 指定开始升高、到达高处、开始下降、恢复原高度的中心 x 位置。

```bash
python3 formation/run.py --scenario low_wall --manual-center --manual-deformation --check-gradient
```

森林场景的起始中心 x 为 -18 米，其余预设为 -10 米。ROS 启动文件根据场景设置初始中心。自行调整起始中心、高度或边长时，也需更新仿真初始位置。

## 联合目标与梯度

每架机每个内部航点优化一个水平法向偏移，三机共同优化各段时间。目标包含 jerk 平方积分、总时间、同一时刻相对位置误差、单机参考跟随，以及障碍、间距、速度和加速度惩罚。

代价在各共同时间段中按归一化进度采样。期望相对位置由引导点线性插值得到，时间变化对积分权重和采样位置的影响计入梯度。MINCO 伴随求导将系数梯度传回航点和时间，再投影到固定法向。

`--check-gradient` 在随机扰动变量上比较解析方向导数与中央差分，并额外设置碰撞和运动限制，覆盖激活的惩罚项。该检查不以优化器自身返回的收敛状态代替梯度验证。

## 验收边界

轨迹按不超过约 0.01 秒的时间步长导出。速度和加速度极值使用原仓库多项式求根工具计算。障碍距离与机间距离结合全局速度极值、最大导出步长，计算采样点之间的保守下界。

验收要求这些下界满足安全尺寸、速度和加速度满足配置上限、高度恒定，并在最后 5% 时间内恢复参考队形。计算使用双精度数值求根与浮点运算。另在采样点检查 ROS 消息转为 float32 后的位置误差。

浏览器回放采用规划轨迹的理想位置。后续还需要控制器跟踪、扰动和三维场景验证。这些确定场景的结果不能代表任意地图的成功率。

## ROS1 三机仿真

在 WSL 的仓库根目录执行第一行，其余命令在容器里运行。

```bash
bash docker/enter.sh bash
cd /Diff-Planner
catkin_make
source devel/setup.bash
roslaunch formation_ros demo.launch scenario:=narrow
```

支持 `scenario:=open`、`scenario:=wide`、`scenario:=narrow`、`scenario:=slalom`、`scenario:=low_wall`、`scenario:=narrow_step`、`scenario:=mixed_course`、`scenario:=original_forest` 和 `scenario:=forest_clearing`。启动后，`formation_ros` 调用 C++ 联合求解器，将通过验收的分段多项式发给原仓库的三个 `traj_server`。三条消息使用同一开始时间。三个 `poscmd_2_odom` 节点将位置指令转换为仿真里程计，RViz 根据里程计更新机体位置。`mixed_course` 默认使用能显示全程的 RViz 视图。

如需手动触发，启动时加上 `auto_start:=false`，随后在加载了同一工作区的另一个容器终端执行 `rosservice call /formation/start "{}"`。无需窗口时可以加 `rviz:=false`。

如需对照旧变形窗口，启动时加 `manual_deformation:=true`。

运行结束后，`formation/results/<场景名>_auto/ros_execution.csv` 保存三机里程计，`ros_execution_metrics.json` 保存终点误差。用下列命令把里程计对齐到共同时间网格并核对误差、间距和障碍净距。

```bash
python3 formation/check_ros_execution.py formation/results/narrow_auto
```

该仿真一次性求解整段轨迹，按理想位置指令生成里程计。原来的 `playback_ros.py` 也可在单独的 ROS 会话中显示已有 CSV。

### 容器内 RViz 操作

`roslaunch formation_ros demo.launch scenario:=narrow` 默认在容器内打开 ROS Noetic 的 RViz。WSLg 把窗口显示到 Windows 桌面。工程配置已启用 RViz 自带的 **Move Camera** 工具。选中窗口顶部的 **Move Camera**，然后在中间的 3D 画面操作。

| 操作 | 效果 |
|---|---|
| 左键拖动 | 围绕当前焦点旋转视角 |
| 中键拖动，或 `Shift` 加左键拖动 | 平移视角 |
| 滚轮 | 缩放视角 |
| 左侧 `Displays` 中勾选 `Grid` 或 `Formation` | 显示网格，或显示障碍、三机和轨迹 |

彩色球表示三架机的位置，彩色长线表示规划轨迹，连接三颗球的线表示当前队形。森林场景需要先完成规划才会显示障碍和飞机。规划结束后仍只有网格时，检查 `Fixed Frame` 是否为 `world`，以及 `Formation` 的话题是否为 `/formation/markers`。

要重跑或换场景，在启动仿真的终端按 `Ctrl+C`，等它退出后重新执行 `roslaunch`。例如，`scenario:=forest_clearing` 用于观察在林间空地恢复三角形编队。

若容器内 RViz 已启动，但 Windows 上不弹窗，同时 WSLg 的 `/mnt/wslg/weston.log` 反复出现 `rdp_allocate_shared_memory` 的 I/O 错误，先保存工作并结束正在运行的 WSL 任务，再在 **Windows PowerShell** 执行 `wsl --shutdown`。该命令会关闭所有 WSL 会话。之后重新打开 Ubuntu，进容器按原命令启动仿真。

### WSLg GPU 渲染

若拖动视角时卡顿，可在仿真容器里加 `rviz:=false` 启动仿真，再从另一个 **WSL Ubuntu 终端**进入仓库根目录，单独打开 GPU 版 RViz。两处使用同一个场景名。

```bash
# 容器内
roslaunch formation_ros demo.launch scenario:=forest_clearing rviz:=false

# WSL Ubuntu，仓库根目录
bash docker/rviz_gpu.sh forest_clearing
```

GPU 窗口通过正在运行的仿真容器连接 ROS。启动时会打印 `OpenGL renderer string: D3D12 (...)` 以确认硬件渲染。窗口关闭后，查看器容器自动退出。GPU 用于画面渲染，规划求解仍在 CPU 上运行。

## ROS 2 RViz2 回放

在 WSL 的 ROS 2 Lyrical 环境中，可以把上一步记录的 `ros_execution.csv` 直接在 RViz2 中播放。两个终端都从仓库根目录执行。第一个终端启动 RViz2。

```bash
source /opt/ros/lyrical/setup.bash
QT_QPA_PLATFORM=xcb rviz2 -d formation/formation_ros2.rviz
```

第二个终端启动回放。

```bash
source /opt/ros/lyrical/setup.bash
python3 formation/playback_ros2.py formation/results/narrow_auto --loop
```

回放节点将三机记录按同一时间对齐，发布 `/formation/markers`。默认按记录速度播放，可用 `--speed 1.85` 加速。去掉 `--loop` 后播完停在终点。这条链路只需要 ROS 2 与已保存的记录，原规划和仿真仍在 Noetic 中运行。

## 与原仓库的关系

本模块位于独立 `formation/` 目录。原 ROS 规划器、单机启动流程和 MOCHA 源码继续作为对照。第一版采用与 MOCHA 一致的固定法向参数化，在新增集中式后端中联合三机变量。

理论计划见 [第一版理论计划](../docs/第一版理论计划.md)。

当前验证记录见 [第一版实现与验收](../docs/第一版实现与验收.md)。
