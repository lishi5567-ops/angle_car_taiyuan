
int16 location_status              # 定位模式: 0 GNSS; 1 SLAM; 2 LRL
int16 location_coordinate          # 发布坐标系(默认2): 0 WGS84-UTM/NED北东地; 1 ROS-WORLD/ENU东北天(小值); 2 ROS-WORLD/ENU东北天(大值)
int16 location_warnning            # 异常情况: 0 正常; 1 初始化不成功; 2 GNSS多路径漂移; 

float64 location_sigma_p           # 定位质量: 平移方差,米制
float64 location_sigma_r           # 定位质量: 旋转方差

float64 location_traversed         # 定位里程: 每次启动后由车后轴定位输出位累加，公里

float64 time_stamp                 # location_msg发布的时间戳             (主)
float64 time_offset_tractor        # 定时器发布时间与里程计接收时间偏差
float64 time_offset_trailer        # 主挂夹角雷达时间戳与定时器发布时间偏差

float64 link_angle                 # 原始主挂夹角数据                          
float64 sync_link_angle            # 同步后主挂夹角数据

# tractor后轴同步定位数据 :                                                (主)
float64 tractor_pose_x             # 位置xyz,米制
float64 tractor_pose_y
float64 tractor_pose_z
float64 tractor_pose_yaw           # 姿态ypr,弧度
float64 tractor_pose_pitch
float64 tractor_pose_roll
float64 tractor_velocity_x         # 速度xyz,米制(组合导航赋值/匀速推算)
float64 tractor_velocity_y
float64 tractor_velocity_z
float64 tractor_velocity
float64 tractor_acceleration_x     # 加速度, 米制(组合导航赋值)
float64 tractor_acceleration_y
float64 tractor_acceleration_z
float64 tractor_rate_yaw           # 角速度, 弧度(组合导航赋值)
float64 tractor_rate_pitch
float64 tractor_rate_roll

# trailer后轴同步定位数据 :                                                (主)
float64 trailer_pose_x
float64 trailer_pose_y
float64 trailer_pose_z
float64 trailer_pose_yaw
float64 trailer_pose_pitch
float64 trailer_pose_roll
float64 trailer_velocity_x         # 速度xyz,米制(默认匀速推算，挂安装组合导航时可赋值)
float64 trailer_velocity_y
float64 trailer_velocity_z
float64 trailer_velocity
float64 trailer_acceleration_x     # 加速度(默认为0, 挂安装组合导航时赋值)
float64 trailer_acceleration_y
float64 trailer_acceleration_z
float64 trailer_rate_yaw           # 角速度(默认为0, 挂安装组合导航时赋值)
float64 trailer_rate_pitch
float64 trailer_rate_roll

# GNSS速度: 输出位与tractor后轴一致，用于直接输入或推算对比                   （可选）                                
float64 east_velocity
float64 north_velocity
float64 up_velocity
float64 wheel_velocity

# truck预测位姿数据(碰撞预警) :                                           （可选）
float64 future_time                # 预测future_time秒后
float64 future_tractor_pose_x
float64 future_tractor_pose_y
float64 future_tractor_pose_z
float64 future_tractor_pose_yaw
float64 future_tractor_pose_pitch
float64 future_tractor_pose_roll
float64 future_trailer_pose_x
float64 future_trailer_pose_y
float64 future_trailer_pose_z
float64 future_trailer_pose_yaw
float64 future_trailer_pose_pitch
float64 future_trailer_pose_roll


