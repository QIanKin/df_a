# 三机编队第一版

本模块针对已知静态地图、固定高度、三架同构无人机，实现集中式法向航点与共同分段时间优化。C++ 直接包含原仓库的 `poly_traj_utils.hpp` 和 `lbfgs.hpp`，复用 MINCO 与 L-BFGS。新增联合目标和水平法向参数化。

Python 读取 JSON 场景，生成中心直线及三机引导点，调用 C++ 求解器，再检查输出轨迹。窄通道的变形进度由引导生成规则预先安排。当前三个测试场景的中心直线已知可通过，尚未实现通用地图的中心路径搜索。

## 编译与运行

在 WSL Ubuntu 中进入仓库根目录。需要 CMake、C++14 编译器和 Eigen3。当前机器已有这些依赖。

```bash
cmake -S formation -B formation/build -DCMAKE_BUILD_TYPE=Release
cmake --build formation/build -j 2
python3 formation/run.py --scenario open --check-gradient
python3 formation/run.py --scenario wide --check-gradient
python3 formation/run.py --scenario narrow --check-gradient
```

运行目录为 `formation/results/<场景名>/`。

| 文件 | 内容 |
|---|---|
| `preview.html` | 可独立打开的交互回放，支持暂停和拖动时间 |
| `paths.svg` | 俯视路径图 |
| `trajectory.csv` | 同一物理时刻的三机位置、速度、加速度及编队参考 |
| `metrics.json` | 数值验收结果 |
| `solver.json` | 求解状态、代价、耗时与函数评价次数 |
| `derivative_bounds.json` | 利用原多项式工具的驻点求根计算速度、加速度极值 |
| `scenario.json` | 本次配置副本 |

Python 场景工具使用标准库，可以直接使用系统 Python。ROS1 回放脚本还需要 Noetic 的 Python 消息与客户端库。

## 三个场景

三机高度 1 米，三角形边长 2 米，安全半径 0.25 米，要求中心间距至少 0.7 米，速度上限 2 米每秒，加速度上限 2 米每平方秒。

- `open` 为空旷环境，三角形共同前进。
- `wide` 的通道宽 3.4 米，保持三角形通过。
- `narrow` 的通道宽 1.4 米，提前由三角形转为纵队，通过后恢复。

在 `scenarios/*.json` 中修改盒状墙体范围、运动上限和安全尺寸。每个盒子由 `[xmin,ymin,zmin,xmax,ymax,zmax]` 表示。

当前中心路径沿 x 轴从 -10 到 10 米。变形在中心位置 -7 到 -4 米间平滑完成，4 到 7 米间恢复。这是第一版固定场景规则，未实现按任意障碍分布自动选择变形时机。

## 联合目标与梯度

每架机每个内部航点优化一个水平法向偏移，三机共同优化各段时间。目标包含 jerk 平方积分、总时间、同一时刻相对位置误差、单机参考跟随，以及障碍、间距、速度和加速度惩罚。

代价在各共同时间段中按归一化进度采样。期望相对位置由引导点线性插值得到，时间变化对积分权重和采样位置的影响计入梯度。MINCO 伴随求导将系数梯度传回航点和时间，再投影到固定法向。

`--check-gradient` 在随机扰动变量上比较解析方向导数与中央差分，并额外设置碰撞和运动限制，覆盖激活的惩罚项。该检查不以优化器自身返回的收敛状态代替梯度验证。

## 验收边界

轨迹按不超过约 0.01 秒的时间步长导出。速度和加速度极值使用原仓库多项式求根工具计算。障碍距离与机间距离结合全局速度极值、最大导出步长，计算采样点之间的保守下界。

验收要求这些下界满足安全尺寸、速度和加速度满足配置上限、高度恒定，并在最后 5% 时间内恢复参考队形。计算使用双精度数值求根与浮点运算，其结果属于数值验收，尚未经过区间算术的形式验证。

回放采用规划轨迹的理想位置。后续还需要控制器跟踪、扰动和三维场景验证。三个确定场景的结果不能代表任意地图的成功率。

## ROS1 与 RViz 回放

在可用的 Noetic 环境中，分别开启三个终端。每个终端先加载 Noetic 环境，并进入仓库根目录。

```bash
roscore
```

```bash
python3 formation/playback_ros.py formation/results/narrow
```

```bash
rviz -d formation/formation.rviz
```

回放发布 `/formation/markers` 和 `/formation/drone_0/odom` 至 `/formation/drone_2/odom`。轨迹首先由离线联合求解器生成，回放节点按时间显示已验证结果。尚未接入原 `DiffReplanFSM` 的在线状态反馈循环。

## 与原仓库的关系

本模块位于独立 `formation/` 目录。原 ROS 规划器、单机启动流程和 MOCHA 源码继续作为对照。第一版采用与 MOCHA 一致的固定法向参数化，在新增集中式后端中联合三机变量。

理论计划放在 `../docs/第一版理论计划.md`。后续先验证 Noetic 环境和原版单机，再决定联合后端的 ROS 请求接口、实际状态反馈和完整地图输入方式。

当前验证记录见 [第一版实现与验收](../docs/第一版实现与验收.md)。
