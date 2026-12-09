## 1. Prerequisites
### 1.1 **Ubuntu** and **ROS2**
Ubuntu 64-bit 22.04.
ROS Humble. [ROS2 Installation](https://docs.ros.org/en/humble/)

### 1.2. **serial**
~~~
git clone https://github.com/RoverRobotics-forks/serial-ros2.git
cd serial-ros2
mkdir build && cd build
cmake ..
make -j$(nproc)
sudo make install
~~~

### 1.3. **eigen**
sudo apt-get install libeigen3-dev

## 2. Build
在工作空间文件夹中：
终端输入：
~~~
colcon build --packages-select quadrotor_msgs
source install/setup.bash
colcon build
~~~

## 3. Source
source install/setup.bash

## 4. 如果用到串口需要配置权限
sudo chmod 777 /dev/ttyACM0

## 5. 运行launch文件
ros2 launch fcu_core fcu_core_launch.py

## 6. fcu_bridge_001 位置偏移参数

在 `fcu_core_ros2/launch/fcu_core_launch.py` 中修改 `fcu_bridge_001_node` 的参数。
三个参数默认均为 `0.0`，单位为米，使用 FLU（前、左、上）轴向，启动时读取，修改后需重启节点。

| 参数 | 作用 |
| --- | --- |
| `odom_init_x/y/z` | 给外部定位 `~/odometry_001` 加偏移，再将 y、z 取反，发给飞控。默认输入重映射为 `/vins_estimator/odometry`。 |

具体换算如下（`odom` 为输入 FLU 位置；`pose` 为本工程飞控回传值，按厘米处理；`target` 为任务输入的 FRU 目标）：

```text
外部定位 -> 飞控：
  x =  odom.x + odom_init_x
  y = -(odom.y + odom_init_y)
  z = -(odom.z + odom_init_z)

飞控反馈 -> ROS map：
  x =  pose.x * 0.01
  y = -pose.y * 0.01
  z =  pose.z * 0.01

任务目标 -> 飞控（FRU）：
  x = target.x
  y = target.y
  z = target.z
```

`path_target_001` 显示地图中的目标，即 `(target.x, -target.y, target.z)`。
这些参数只做平移，姿态、速度和加速度不受影响；`motion_001` 动捕输入沿用原有换算，不应用 `odom_init_*`。
002～006 节点未增加外部定位偏移参数配置。

## 7. fcu_server_001 远程连接

`fcu_server_001` 运行在机载电脑，监听所有网卡的 TCP `10001` 端口。远程电脑作为客户端连接
`机载电脑IP:10001`，使用与 `fcu_core_v2` 相同的 MAVLink v1 协议，系统 ID 为 `254`，组件 ID 为
`MAV_COMP_ID_MISSIONPLANNER`。本次仅新增 001 server。

编译并启动（先按前文编译 `quadrotor_msgs`）：

```bash
colcon build --packages-select fcu_core
source install/setup.bash
ros2 launch fcu_core fcu_core_launch.py
```

主 launch 默认启动 001 server。可修改监听端口和心跳超时，或关闭 server：

```bash
ros2 launch fcu_core fcu_core_launch.py server_port:=10001 server_heartbeat_timeout:=5.0
ros2 launch fcu_core fcu_core_launch.py enable_server_001:=false
```

已有 bridge 正在运行时，可单独启动 server；两个启动方式选一个，避免重复占用端口：

```bash
ros2 launch fcu_core fcu_server_001_launch.py server_port:=10001
```

远程客户端每秒发送一次 `HEARTBEAT`；server 每秒回传一次心跳。收到客户端心跳后开始转发遥测。
连接后一直不发心跳，或者最后一次心跳距今超过 5 秒，都会关闭当前连接并等待重连。
超时使用单调时钟，不受 ROS 仿真时间影响；断线只关闭远程连接，不额外生成飞行控制指令。
节点参数为 `DRONE_PORT`（1～65535）和 `HEARTBEAT_TIMEOUT`（秒，默认 5.0）。

### 7.1 协议与 ROS2 话题

下表为两个 launch 配置后的话题。直接 `ros2 run` 时，`~/command`、`~/mission_001`、
`~/goal_001`、`~/odom_global_001` 保持节点私有名称，需要自行 remap。

| 方向 | MAVLink 消息 | ROS2 话题 / 行为 |
| --- | --- | --- |
| 远程 → 机载 | `SET_MODE` | `/fcu_command/command`：AUTO_ARMED → 1，AUTO_DISARMED → 2 |
| 远程 → 机载 | `COMMAND_LONG` | TAKEOFF → 3，LAND → 4；DO_FOLLOW 的 param1 为 1/2/3/5 时转为 1011/1012/1013/1005 |
| 远程 → 机载 | `SET_POSITION_TARGET_LOCAL_NED` | 非 MISSION 帧：发布 `/fcu_mission/mission_001` 的 11 个目标值，并发布 command 102 |
| 远程 → 机载 | `SET_POSITION_TARGET_LOCAL_NED` | MISSION 帧：发布 `/move_base_simple/goal`，frame 为 map，位置从 FRU 转为 FLU |
| 远程 → 机载 | `SET_GPS_GLOBAL_ORIGIN` | `/fcu_bridge_001/gnss_origin` → 001 bridge → 飞控 |
| 机载 → 远程 | `SET_GPS_GLOBAL_ORIGIN` | 飞控确认原点后，001 bridge 发布 command 2003，server 回传原点 |
| 机载 → 远程 | `GLOBAL_VISION_POSITION_ESTIMATE` | 订阅 `/odom_global_001`，位置从 FLU 米转为 FRU 厘米，pitch、yaw 取反 |
| 机载 → 远程 | `GLOBAL_POSITION_INT` | 订阅 `/gnss_global_001`，经纬度乘 1e7，高度从米转为毫米 |
| 机载 → 远程 | `BATTERY_STATUS` | 订阅 `/fcu_bridge_001/battery_state`，电压放入 voltages[1]（mV），电流为 cA |
| 机载 → 远程 | `HEARTBEAT` | 001 bridge 的 command 2001/2002 分别表示未解锁/已解锁，决定回传心跳的 armed 位 |

mission 数组顺序保持旧版：`[yaw, yaw_rate, x, y, z, vx, vy, vz, ax, ay, az]`。
原点高度保持旧版自定义的厘米单位；GNSS 状态仍通过 `GLOBAL_POSITION_INT.hdg` 和
`NavSatFix.status.service` 传递。这些约定与标准 MAVLink 的字段语义存在差异，客户端需沿用旧版解码。

001 bridge 新增完整电池状态发布、GNSS 原点订阅和 2001/2002/2003 状态通知，保留已有
`batt_now_001` 电压话题及定位偏移行为。外部原点一旦指定，不再被自动 GNSS 原点覆盖。
网络服务独立于串口：没有远程连接时仍可处理 ROS 回调，断线后会清空该连接的解析和发送缓存。

控制命令沿用旧工程的共享 `/fcu_command/command` 话题。当前主 launch 同时启动 001～006 bridge，
因此解锁、起飞、降落等共享命令会被所有已连接的 bridge 接收；001 的遥测、任务目标和原点由 001 通道处理。
`DO_FOLLOW param1=5` 保留 1005 的协议转发，当前 ROS2 `fcu_mission` 尚未实现旧版的自由跟随算法。

### 7.2 验证

```bash
colcon test --packages-select fcu_core --ctest-args -R '^fcu_server' --output-on-failure
colcon test-result --verbose
```

`test_fcu_server_connection.cpp` 使用真实 TCP 回环连接验证拆包、粘包、CRC、发送数据、断线重连、
心跳超时和发送队列上限，可在无 ROS 的 Linux 环境单独编译运行：

```bash
g++ -std=c++14 -fsanitize=address,undefined -fno-sanitize-recover=all \
  fcu_core_ros2/test/test_fcu_server_connection.cpp -o /tmp/test_fcu_server_connection
/tmp/test_fcu_server_connection
```

`test_fcu_server_001_ros.py` 启动真实 server，并将全部话题重映射到独立测试名称，验证远程命令、
任务、goal、原点确认、电池/GNSS/里程计遥测及解锁心跳；无需连接飞控，也不向实际控制话题发消息。
该测试需要 ROS2 Humble 和 `rclpy`。已在香橙派 5 Max 的 ARM64 / ROS2 Humble 环境完成
`fcu_core` 编译，TCP 测试与 ROS2 隔离联调测试均通过；实际飞控和原远程客户端互通仍需验证。
