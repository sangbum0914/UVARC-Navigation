### **DDS Tuning**

```
sudo sysctl net.ipv4.ipfrag_time=3
sudo sysctl net.ipv4.ipfrag_high_thresh=134217728 
```

### **vectornav**

```
cd ~/uvarc_1023/sensors/vectornav_ws && source ./install/setup.sh
sudo chmod 666 /dev/ttyUSB0
ros2 launch vectornav vectornav.launch.py
```

### **camera**

```
cd ~/uvarc_1023/sensors/dai_ws/ && source ./install/setup.sh
ros2 launch depthai_examples stereo.launch.py
```

### **livox**

```
cd ~/uvarc_1023/sensors/avia_ws/ws_livox && source ./install/setup.sh
ros2 launch livox_ros2_driver livox_lidar_msg_launch.py
```

### **pixhawk**

```
cd ~/uvarc_1023/sensors/pixhawk_ws/px4_msgs && source ./install/setup.bash 
MicroXRCEAgent udp4 -p 8888
```

### **nav_master**

```
cd ~/uvarc_1023/nav_master/ && source ./install/setup.bash
ros2 launch master_package master_package_launch.py
```

```
cd ~/uvarc_1023/nav_master/ && source ./install/setup.bash
ros2 run master_package nav_manager_node_sejongModule
```

### **ros2 bag record** 

```
ros2 bag record -o test0 /fmu/out/sensor_combined /fmu/out/vehicle_gps_position /left/image_raw /right/image_raw /vectornav/imu /livox/imu /livox/lidar /ugv/rpm /ugv/steering /navigation_sol /smsckf_nesl/imu_state /lio/covariance /lio/pose  
```

### data_save python

```
cd ~/uvarc_1023/eval/ && python3 data_save.py
```

```
ros2 bag record -o result_test1 /navigation_sol /smsckf_nesl/imu_state /lio/covariance /lio/pose  
```

### Px4 driver & msgs 

##### Px4 Micro-XRCE-DDS 

```
cd ~/UVARC_navigation/sensor_drivers/pixhawk_ws/Micro-XRCE-DDS-Agent
mkdir build
cd build
cmake ..
make -j$(nproc)
sudo make install
sudo ldconfig /usr/local/lib/
```

##### Px4 msgs

```
cd ~/UVARC_navigation/sensor_drivers/pixhawk_ws/px4_msgs
colcon build 
source ~/UVARC_navigation/sensor_drivers/pixhawk_ws/px4_msgs/install/setup.bash
```

### Livox_driver

##### Livox_SDK

```
cd ~/UVARC_navigation/sensor_drivers/avia_ws/Livox-SDK
cd build && cmake .. -DCMAKE_CXX_FLAGS="-fPIC"
make -j$(nproc)
sudo make install
```

##### livox_ros_driver

```
cd ~/UVARC_navigation/sensor_drivers/avia_ws/ws_livox
colcon build 
source ~/UVARC_navigation/sensor_drivers/avia_ws/ws_livox/install/setup.bash
```



```
cd ~/UVARC_navigation/nav_master/src/FAST_LIO_KU/
```



