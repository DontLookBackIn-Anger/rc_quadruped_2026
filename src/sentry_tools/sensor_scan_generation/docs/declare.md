# 输入话题 (Subscribers)：
    lidar_odometry (nav_msgs::msg::Odometry): 雷达的当前里程计（通常由前端 Lidar SLAM 节点发布，表示雷达在全局/Odom系下的位姿）。
    registered_scan (sensor_msgs::msg::PointCloud2): 配准后的点云（通常是基于全局/Odom系的点云）。

# 输出话题 (Publishers)：
    sensor_scan (sensor_msgs::msg::PointCloud2): 转换回雷达局部坐标系的单帧点云。
    odometry (nav_msgs::msg::Odometry): 机器人底盘在 Odom 系下的里程计（包含位姿和计算出的速度）。
    /tf (TransformBroadcaster): 发布 Odom 到 Chassis（底盘）的坐标系变换。