# 启动仿真（rviz和gazebo一键启动）
ros2 launch mower_description mower_gazebo.launch.py 2>&1 | grep -v "blade_trajectory_controller"

# 传感器支持列表
	传感器 			topic			
	深度相机 RGB		/mower/camera/image_raw
	深度相机 Depth		/mower/camera/depth/image_raw
	深度相机 点云		/mower/camera/points		
	雷达			/scan
	超声波			/mower/ultrasonic/scan
	IMU			/mower/imu/data

# 机器人状态
	状态名			topic
	里程计			/odom
	关节状态		/joint_states
	坐标变换		/tf /tf_static
	速度			/cmd_vel
	刀盘轨迹控制		/mower/blade/set_joint_trajectory
	电机状态		/mower/cutting_motor/status
	档位可视化		/mower/gear_marker


# 启动 Gazebo + 机器人 + VFH*
ros2 launch mower_vfh_star mower_vfh_star_gazebo.launch.py 2>&1 | grep -v "blade_trajectory_controller"

# VFH* 演示说明
- 默认会向参数里的演示目标点 (6.0, 2.0) 自动规划并避障前进
- RViz 由 mower_description 的启动文件统一拉起，VFH* 只复用该 RViz 配置
- 可在 RViz 中选择 `2D Goal Pose` 工具，向 `/goal_pose` 发送新的目标点
- VFH* 节点输出：
	局部规划路径		/vfh_star/planned_path
	候选方向/直方图可视化	/vfh_star/markers


# 切割电机档位开启与关闭
## 启动一档
ros2 service call /gmower/cutting_motor/control mower_description/srv/CuttingMotorControl "{speed_level: 1}"

## 启动二档
ros2 service call /gmower/cutting_motor/control mower_description/srv/CuttingMotorControl "{speed_level: 2}"

## 启动三档
ros2 service call /gmower/cutting_motor/control mower_description/srv/CuttingMotorControl "{speed_level: 3}"

## 关闭电机
ros2 service call /gmower/cutting_motor/control mower_description/srv/CuttingMotorControl "{speed_level: 0}"



