## UVARC Navigation

This is the **integrated navigation algorithm** of the respective teams in **UVARC navigation research team**. This consists of **VIO**, **LIO**, and **INS/GNSS** algorithms and includes **the master** to manage them. The initial version is implemented for experiments at Chungbuk Nat'l Univ. C-track in 2024. **GNSS-based switching** between the sub-algorithms is performed in the master module.

![알고리즘 flowchart.png](media/알고리즘_flowchart.png)

![알고리즘 flowchart.png](media/시나리오.png)


### 0. Prerequisites

#### Environment

- Ubuntu 22.04
- ROS2 Humble, desktop-full
- ROS2 Humble PCL library


#### Px4 DDS driver & msgs (Pixhawk)

- **Px4 Micro-XRCE-DDS** 

```
cd ~/UVARC_navigation/sensor_drivers/pixhawk_ws/Micro-XRCE-DDS-Agent
mkdir build
cd build
cmake ..
make -j$(nproc)
sudo make install
sudo ldconfig /usr/local/lib/
```

- **Px4 msgs** 

```
cd ~/UVARC_navigation/sensor_drivers/pixhawk_ws/px4_msgs
colcon build 
source ~/UVARC_navigation/sensor_drivers/pixhawk_ws/px4_msgs/install/setup.bash
```

#### Livox SDK & livox ros2 driver (Livox AVIA)

- **Livox SDK** 

```
cd ~/UVARC_navigation/sensor_drivers/avia_ws/Livox-SDK
cd build && cmake .. -DCMAKE_CXX_FLAGS="-fPIC"
make -j$(nproc)
sudo make install
```

-  **Livox ros2 driver**

```
cd ~/UVARC_navigation/sensor_drivers/avia_ws/ws_livox
colcon build 
source ~/UVARC_navigation/sensor_drivers/avia_ws/ws_livox/install/setup.bash
```

### 1. Build

Enter the folder (name: UVARC_navigation)

```
cd UVARC_navigation
```

Build

```
colcon build
```

Environment setting

```
source ./install/setup.bash
```



### 2. Run

This algorithm starts with INS/GNSS and master, and switches to VIO or LIO if both the lat/lon condition and the static condition are met. It is managed by a single, below command, which also runs rviz2.

```
ros2 launch master_package master_package_launch.py
```



### 3. Sample

This is sample bag file 

or Sample bag file can be downloaded from here



10월 21일 bag file 공유해 줄 수 있는 수단 고민 좀 부탁행

