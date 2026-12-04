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
六个参数默认均为 `0.0`，单位为米，使用 FLU（前、左、上）轴向，启动时读取，修改后需重启节点。

| 参数 | 作用 |
| --- | --- |
| `odom_init_x/y/z` | 给外部定位 `~/odometry_001` 加偏移，再将 y、z 取反，发给飞控。默认输入重映射为 `/vins_estimator/odometry`。 |
| `pos_init_x/y/z` | 给飞控回传的位置转换成 FLU、米之后的值加偏移，发布到 `odom_global_001`，实际轨迹也使用该位置。发送目标点时做反向换算。 |

具体换算如下（`odom` 为输入 FLU 位置；`pose` 为本工程飞控回传值，按厘米处理；`target` 为任务输入的 FRU 目标）：

```text
外部定位 -> 飞控：
  x =  odom.x + odom_init_x
  y = -(odom.y + odom_init_y)
  z = -(odom.z + odom_init_z)

飞控反馈 -> ROS map：
  x =  pose.x * 0.01 + pos_init_x
  y = -pose.y * 0.01 + pos_init_y
  z =  pose.z * 0.01 + pos_init_z

任务目标 -> 飞控（FRU）：
  x = target.x - pos_init_x
  y = target.y + pos_init_y
  z = target.z - pos_init_z
```

`path_target_001` 保持显示地图中的目标，即 `(target.x, -target.y, target.z)`，
不减去偏移，以便与同为 `map` 坐标的实际位置、轨迹一致。
这些参数只做平移，姿态、速度和加速度不受影响；`motion_001` 动捕输入沿用原有换算，不应用 `odom_init_*`。
002～006 节点未增加参数配置，其公共目标发送逻辑使用默认的零偏移。
