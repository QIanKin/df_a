# Guide8 机载部署与只读自检

当前只开放传感器和推理自检。规划器和轨迹服务器可单独编译，保留 MOCHA 和长方体独立安全检查。自检不会启动它们，也不连接飞控。请勿用旧实飞 launch 代替自检。

## 在目标机编译

使用 ROS 1 Noetic 的 Bash 终端，在本分支仓库根目录运行。需已安装 catkin、Eigen3、PCL、cv_bridge、pcl_conversions、message_filters、rosbag、visualization_msgs 等原工程依赖和 Python 3。准备与目标 CPU 架构匹配的 ONNX Runtime C++ SDK（测试版本 1.20.1）。下面假设 SDK 解压到 ~/onnxruntime，含 include 和 lib，Orin 需 Linux ARM64 库。无需复制 PC 的编译目录、历史训练包、教师数据、日志或 Python 训练环境。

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

配准点云只有命中点，无法直接提供规划器检查所需的逐射线观测状态。未观测区域必须保留未知状态。需另行验证 Mid-360 原始回波、外参、时延、真实状态和目标、机身尺寸与安全检查，再做完整闭环回放。此版本没有把只读输入直接接到控制输出。尚未在 Orin 上验证。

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

有图形桌面和 RViz 时，复制回放程序末尾打印的 view.sh 命令。它使用单独的本地 ROS master 循环播放派生包，仅播放 /guide8_replay/cloud 和 /guide8_shadow/markers。关闭窗口退出。实时观察时，在 shadow.sh 运行期间另开同一 ROS 环境的终端运行 bash guide8/scripts/view.sh。蓝色箭头表示机体姿态，粉色球表示虚拟目标，八个金色点和橙线表示网络引导，不代表 MOCHA 轨迹或安全通道。

## Accepted Memory 的边界

规划器私有参数 ~guide8_model 指向 memory.onnx，~guide8_accepted 设为 true 时启用。只有本轮新预测的完整八点通过验证、且规划器采用对应 learned_side 轨迹，才写入原始记忆。拒绝、复用、截短和替代轨迹不更新记忆。跨目标、跨坐标系、时间倒退或超过 1.5 秒失效。采用事件不能证明机体已经执行。

```bash
bash guide8/scripts/shadow.sh accepted
```

只读模式和普通传感器录包没有规划器采用事件，Accepted 始终不写入，显示 no commits。它们只检查数据和网络链路，不可据此比较闭环通行率。自检另用模拟采用事件检查写入、拒绝和过期逻辑。
