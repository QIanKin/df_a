# Guide8 机载部署与只读自检

实机只开放传感器和推理自检。仿真快照可在独立离线入口验证规划。规划器和轨迹服务器可单独编译，保留 MOCHA 和长方体独立安全检查。自检不会启动它们，也不连接飞控。请勿用旧实飞 launch 代替自检。

## 在目标机编译

使用 ROS 1 Noetic 的 Bash 终端，在本分支仓库根目录运行。需已安装 catkin、Eigen3、PCL、cv_bridge、pcl_conversions、message_filters、rosbag、topic_tools、visualization_msgs 等原工程依赖和 Python 3。准备与目标 CPU 架构匹配的 ONNX Runtime C++ SDK（测试版本 1.20.1）。下面假设 SDK 解压到 ~/onnxruntime，含 include 和 lib，Orin 需 Linux ARM64 库。无需复制 PC 的编译目录、历史训练包、教师数据、日志或 Python 训练环境。

```bash
export ONNXRUNTIME_ROOT="$HOME/onnxruntime"
bash guide8/scripts/build.sh && bash guide8/scripts/check.sh
```

脚本仅链接所需的六个 ROS 包，在 build/guide8 中单线程编译。检查两个模型的 SHA256、三个程序的动态链接和合成点云推理。末尾应出现 GUIDE8_OFFLINE_OK。若切换机器或 SDK，请在新的构建目录重新编译。build.sh 和 check.sh 可传入同一个独立绝对目录。

两份 ONNX 来自 P1.64 的 Direct 和 Memory（seed 3520）。tests/expected.json 是合成测试基准，由 tests/reference.py 用 NumPy 和 Python ONNX Runtime 生成。日常检查只读基准，逐坐标误差上限为 0.0001 m。不要用重新生成基准来绕过失败。

## 只读接收 Faster-LIO

先确认现有 ROS 主节点已提供下表输入，或在隔离环境回放录包。沿用上述终端，任选一个模型，Ctrl+C 停止。

```bash
bash guide8/scripts/shadow.sh direct
# 停止后切换模型
bash guide8/scripts/shadow.sh memory
```

| 输入 | 类型 | 坐标系 |
|---|---|---|
| /laserMapping/cloud_registered | sensor_msgs/PointCloud2 | camera_init 下的配准 XYZ |
| /laserMapping/odometry | nav_msgs/Odometry | camera_init 到 body |

默认值对应仓库 src/realflight_modules/faster-lio。两路时间戳必须完全相同。若只有 waiting，检查话题、时间戳和坐标系。连续五帧后应看到 Guide8 diagnostic only。重复时间、帧间隔超过 0.2 秒或格式错误会重置历史。时间戳匹配无法保证消息没有传输延迟。

自检使用初始朝向前方 4 米的虚拟目标和合成参考轨迹，打印第一个预测点并发布可视化标记。Memory 使用历史预测，未验证实际执行反馈。它不能证明避障性能。

## 接入控制前仍缺的验证

配准点云只有命中点，无法直接提供规划器检查所需的逐射线观测状态。未观测区域必须保留未知状态。本分支支持下方 P1.78 原始回波旁路诊断。仍须用真实数据验证 Mid-360 原始回波、外参、时延、真实状态和目标、机身尺寸与安全检查，再做完整闭环回放。此版本没有把只读输入直接接到控制输出。尚未在 Orin 上验证。

## 现场先检查和录包

使用厂商配置好的 ROS 1 终端，保持地面静止、不解锁，确认雷达与定位已运行。在仓库根目录执行，无需先编译或安装 ONNX Runtime。

```bash
bash guide8/scripts/field.sh check && bash guide8/scripts/field.sh record
```

看到 CHECK_DONE 代表能读取两路消息头。检查各自坐标系，时间同步由回放核实。默认录制约 30 秒或 512 MiB，至少留 3 GiB。只选择已发布的配准点云、里程计、Livox 雷达、IMU 和 TF。每次新建 ~/guide8-field-XXXXXXXX，保存 check.log、topics.txt、sample.bag 和 info.txt。核对两路消息数量。只有原始 CustomMsg 时可单独运行 record 保存现场数据，无法直接推理。请把整个录包目录带回电脑。

默认话题不匹配时根据 topics.txt 设置 GUIDE8_CLOUD、GUIDE8_ODOM。按实际坐标系设置 GUIDE8_WORLD、GUIDE8_BODY，并在各终端保持一致。改名无法代替坐标变换。

## 离线回放与 RViz

在编译自检通过的电脑上，用同一终端回放最近一次完整录包。先确认打印的文件路径正确。默认使用 Direct，可换成 memory 或 accepted。

```bash
bag=$(ls -t "$HOME"/guide8-field-*/sample.bag | head -1)
echo "$bag"
bash guide8/scripts/replay.sh direct "$bag"
```

直接读文件，无需 ROS master。每次写入新的 ~/guide8-replay-XXXXXXXX，包括 inputs.txt、replay.log、summary.json、世界坐标 points.csv 和 view.bag。pairs 为同步对数，unmatched 为未配对消息数，resets 为输入异常等引发的重置次数。若 predictions 为零，先检查话题、时间戳、坐标系和连续帧数。

有图形桌面和 RViz 时，复制回放程序末尾打印的 view.sh 命令。它使用单独的本地 ROS master 循环播放派生包，仅播放 /guide8_replay/cloud 和 /guide8_shadow/markers。关闭窗口退出。实时观察时，在 shadow.sh 运行期间另开同一 ROS 环境的终端运行 bash guide8/scripts/view.sh。蓝色箭头表示机体姿态，粉色球表示虚拟目标，八个彩色点和橙线表示网络引导，不代表 MOCHA 轨迹或安全通道。

## Accepted Memory 的边界

规划器私有参数 ~guide8_model 指向 memory.onnx，~guide8_accepted 设为 true 时启用。只有本轮新预测的完整八点通过验证、且规划器采用对应 learned_side 轨迹，才写入原始记忆。拒绝、复用、截短和替代轨迹不更新记忆。跨目标、跨坐标系、时间倒退或超过 1.5 秒失效。采用事件不能证明机体已经执行。

```bash
bash guide8/scripts/shadow.sh accepted
```

只读模式和普通传感器录包没有规划器采用事件，Accepted 始终不写入，显示 no commits。它们只检查数据和网络链路，不可据此比较闭环通行率。自检另用模拟采用事件检查写入、拒绝和过期逻辑。

## P1.78　Mid-360 原始回波与 FAST-LIO 只读诊断

地面、不解锁。原始回波仅供观测分析和额外障碍检查。网络仍接收世界系配准点云，保留原模型及虚拟目标。未接入控制，不对轨迹放行。使用 ROS 1、Python 3、rosbag、PyYAML 和匹配平台的 ONNX Runtime。

### 一、确认话题再录制

默认话题对应仓库 Faster-LIO。如果本机的 FAST-LIO 实际发布 /cloud_registered 和 /Odometry，可在同一终端设置以下两行。以 rostopic list -v 为准。

```bash
export GUIDE8_CLOUD=/cloud_registered
export GUIDE8_ODOM=/Odometry
```

原始话题默认 /livox/lidar，可设 GUIDE8_RAW。世界系和里程计子系分别由 GUIDE8_WORLD、GUIDE8_BODY 指定，默认 camera_init、body。要求时间同步，世界系配准点云与里程计同时间戳，里程计表示 IMU 的世界位姿。不能直接用机体系点云，也不能假设其他机身参考点与 IMU 重合。只接收 ROS 1 Livox CustomMsg 原始时间格式，发布普通 PointCloud2 时可继续使用配准模式。

```bash
unset GUIDE8_CAL
bash guide8/scripts/field.sh check && bash guide8/scripts/field.sh record
```

检查 info.txt 中三路消息均非空。保留现场实际生效的 FAST-LIO YAML、时间同步设置和外参标定记录。仅凭话题名或样例 YAML 无法验证安装位置。

### 二、编译后在本机做合成测试

```bash
export ONNXRUNTIME_ROOT="$HOME/onnxruntime"
bash guide8/scripts/build.sh && bash guide8/scripts/check.sh
source build/guide8/devel/setup.bash
export LD_LIBRARY_PATH="$ONNXRUNTIME_ROOT/lib:${LD_LIBRARY_PATH:-}"
python3 -B guide8/tests/mid360.py "$PWD/build/guide8"
```

看到 MID360_GEOMETRY_OK、GUIDE8_OFFLINE_OK、MID360_BAG_OK。测试生成临时合成包，不需要雷达或 ROS master。

### 三、从已核实的配置导出外参并回放

在仓库根目录执行，按提示粘贴实际文件路径。calibrate.py 只转换配置，不做标定。要求 YAML 中 mapping.extrinsic_est_en 为 false，extrinsic_R 和 extrinsic_T 表示雷达到里程计子系的固定变换。若使用在线外参估计、额外机体变换、不同设备时钟或未标定安装，请保持配准模式。不要为通过检查修改现场配置。

```bash
read -r -p 'sample.bag 绝对路径 ' bag
read -r -p '机上实际使用的 FAST-LIO YAML 绝对路径 ' lio
python3 guide8/scripts/calibrate.py "$bag" "$lio" && {
  export GUIDE8_CAL="$(dirname "$(realpath "$bag")")/body_from_lidar.txt"
  bash guide8/scripts/replay.sh direct "$bag"
}
```

脚本从录包读取唯一的雷达 ID 和坐标系，拒绝覆盖已有文件。文件顺序为 world body lidar id tx ty tz R00 … R22，米制、行优先。复用时在同一终端保留 GUIDE8_CAL，设备、坐标系、标定或 ID 更改后须重新核对。回放失败先看输出目录 replay.log、summary.json 和 mid360.csv。

- raw_packets 是读到的原始包数，invalid_packets 是格式或时序异常包数。frames_with_rays 只统计预测时有可用射线的帧。启用原始模式后无有效射线或有无效包，回放返回非零。
- mid360.csv 中 guide_states 从左到右对应八个预测点。红色 B 为机身范围内有命中，黄色 U 为未知或遮挡，蓝色 S 为中心与八角探针均有观测支持。浅蓝短线为抽样显示的命中射线，检查使用全部通过过滤的回波。没有绿色放行信号。
- 原始输入使用 timebase + offset_time 纳秒时刻。只在相邻配对里程计间插值位置和四元数，分别变换发射点和终点。配准点云不再变换。帧间隔和新鲜度上限 0.2 秒，回波窗口至多四包，范围 0.1–5 米，四线，保守接收 tag 0 或 16。无回波不会生成自由空间。命中范围、时间、角域证据不足时保持未知。
- 使用非凸 α 含桨保的估计长宽高 0.550 × 0.550 × 0.178 m（假设定位原点在机身几何中心）和 0.02 m 净距，在每个引导点沿用当前姿态。角域沿用仿真角格近似。现场安装、机身包络、时间偏差、非均匀扫描和运动误差尚未实测。离散探针无法验证整个体积、姿态变化、制动距离或 MOCHA 轨迹。即使全部 S 也不能据此飞行。

确认回放和外参后，在同一 ROS 环境执行 bash guide8/scripts/shadow.sh direct。另开终端运行 bash guide8/scripts/view.sh，可按 Ctrl+C 停止。取消原始模式用 unset GUIDE8_CAL。未提供标定时仅允许配准点云提示障碍，其余点保持未知。

## P1.79 仿真快照离线复核

在上面编译完成的环境中准备五帧仿真快照。开一个独立终端，在仓库根目录执行以下命令。脚本使用本机临时 ROS master，退出后清理，不启动 FSM、轨迹服务器或飞控。实机 shadow 和 bag 回放仍只做传感器与引导点诊断。

```bash
export ONNXRUNTIME_ROOT="$HOME/onnxruntime"
bash guide8/scripts/offline.sh direct "$HOME/下载/Guide8-P179/sim.bin" "$HOME/guide8-checks"
```

输入为小端、无填充的 5 帧二进制数据。每帧先写 11 个 float64（秒、世界位置 xyz、姿态 xyzw、世界速度 xyz），再写 112×728 行优先的 float32 四元组（世界端点 xyz 和状态）。1 为首个回波，0 仅限仿真明确无返回，2 为未知。不能把实机没有回波的方向填成 0。仿真数据不随仓库分发。

机身尺寸统一取自 src/diff_planner/traj_opt/include/optimizer/guide8_body.hpp。带桨保时需要核对安装后的外廓及定位原点。其余配置沿用 P1.76。以最新位置沿世界 X 正方向 4 m 为局部目标，起始加速度设零，初始偏航取里程计，检查第一条网络引导的 MOCHA 候选。未进入恢复重试和执行阶段。可把 direct 换成 memory 或 accepted，单快照不验证跨请求记忆效果。

每次生成独立目录，查看 summary.json、checks.tsv、trajectory.csv 和 run.log。轨迹 CSV 包括被拒绝的候选，禁止用于控制。未得到引导或求解失败时脚本报错，查看 run.log。

- returns_only 对整条轨迹复核，只信任有效回波。缺少制动观测且无可验证曲线制动时拒绝。
- sim_rolling 和 sim_explicit_misses 只用于仿真对照，额外信任明确扫描到量程的空射线。前者检查近期观测与制动，已知障碍检查到终点。后者要求整段均有观测和制动支持。
- probes 是实际制动探测次数。max_reach_m 是最大所需前向距离，含机身投影、反应距离和制动距离，不是障碍净距。reject_time_s 为轨迹内拒绝时刻，通过时为 -1。
- stale 和 injected_body_hit 必须分别因过期和机身内障碍被拒绝。脚本成功仅表示复核流程完成，flight_authorized 始终为 false。

### Real-10 静态录包复核

编译后在仓库根目录运行。下面假定已按上文配置 ONNX Runtime 和外参文件，录包在 HOME 下。

```bash
bash guide8/scripts/real10.sh "$HOME/sample.bag" "${GUIDE8_CAL:?需要外参}" "$HOME/real10" 25 100 195
```

脚本只启动本地独立 ROS master 和离线程序，不启动飞控。每个编号为从零计数的里程计帧，每次使用五帧历史，初速与加速度设零，目标为机头水平方向 4 m。按采样时间回看，允许读取延迟到达的消息，不评估实时到达延迟。每个回波必须有前后姿态。两个包边界均需前进，允许最多 0.5 ms 的时间交叠或包内回跳，按原始点时刻排序，末点必须是最大偏移。此兼容范围来自两包实测，未验证其他固件。

A 使用配准点云，B 使用原始回波，二者用抽样点构造约束。C 与 B 的 Direct 引导点必须一致，构造约束时改用近期密集回波。三组独立复核均用 199 ms 内的有效回波，检查时刻为帧末加 1 ms。所有检测沿用既有净距和地面设置，需另行核实定位原点与机身中心的关系。不得将候选轨迹发送到飞控。

每次新建目录，summary.json 和 comparison.csv 汇总。points.csv 提供世界坐标、最新配准帧、近期原始和最后一个里程计区间的原始触发标志。body.csv 为实测姿态下落入起始机身及净距范围的点，坐标相对里程计原点，单位米。trajectory.csv 为候选轨迹。run.log 记录错误。plan_ms 已包含网络、构约束与求解。indexed_ms 与 linear_ms 仅比较八个引导点的查询，索引构建另计。probes 为零时不能报告制动耗时或制动通过。
