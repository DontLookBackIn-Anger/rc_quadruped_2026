#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
点云保存辅助脚本
订阅ROS2点云话题并保存为PCD文件
支持多种保存方法
"""

import sys
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
import time
import os

# 尝试导入点云处理库
PCL_AVAILABLE = False
OPEN3D_AVAILABLE = False
PCL_TYPE = None

# 优先尝试open3d（更容易安装）
try:
    import open3d as o3d
    import numpy as np
    OPEN3D_AVAILABLE = True
except ImportError:
    pass

# 尝试导入PCL相关库
if not OPEN3D_AVAILABLE:
    try:
        import pcl
        import pcl_conversions
        PCL_AVAILABLE = True
        PCL_TYPE = 'python-pcl'
    except ImportError:
        try:
            # 尝试使用pclpy（另一个PCL Python绑定）
            import pclpy
            from pclpy import pcl
            PCL_AVAILABLE = True
            PCL_TYPE = 'pclpy'
        except ImportError:
            pass

if not OPEN3D_AVAILABLE and not PCL_AVAILABLE:
    print("警告: 未找到点云处理库")
    print("请安装以下之一:")
    print("  1. pip3 install open3d (推荐，更容易安装)")
    print("  2. pip3 install python-pcl (需要编译)")


class PointCloudSaver(Node):
    def __init__(self, topic, output_path):
        super().__init__('point_cloud_saver')
        self.output_path = output_path
        self.received = False
        self.point_cloud_msg = None
        
        self.subscription = self.create_subscription(
            PointCloud2,
            topic,
            self.callback,
            10)
        self.get_logger().info(f'订阅话题: {topic}')
        self.get_logger().info(f'等待点云数据（最多等待15秒）...')
        self.start_time = time.time()
        self.timeout = 15.0  # 15秒超时
        
    def callback(self, msg):
        if not self.received:
            self.point_cloud_msg = msg
            self.received = True
            self.get_logger().info(f'收到点云数据，点数量: {msg.width * msg.height}')
            self.save_point_cloud()
            rclpy.shutdown()
    
    def save_point_cloud(self):
        """保存点云到PCD文件"""
        # 方法1: 使用open3d（推荐，更容易安装）
        if OPEN3D_AVAILABLE:
            try:
                import sensor_msgs_py.point_cloud2 as pc2
                import numpy as np
                
                # 从ROS消息提取点云数据
                points = []
                for point in pc2.read_points(self.point_cloud_msg, field_names=("x", "y", "z"), skip_nans=True):
                    points.append([point[0], point[1], point[2]])
                
                if len(points) == 0:
                    self.get_logger().error('点云数据为空')
                    return False
                
                # 转换为numpy数组
                points_array = np.array(points, dtype=np.float32)
                
                # 创建open3d点云对象
                pcd = o3d.geometry.PointCloud()
                pcd.points = o3d.utility.Vector3dVector(points_array)
                
                # 保存为PCD文件
                o3d.io.write_point_cloud(self.output_path, pcd)
                
                self.get_logger().info(f'点云已保存到: {self.output_path} (点数: {len(points)})')
                return True
            except Exception as e:
                self.get_logger().error(f'Open3D保存失败: {str(e)}')
                print(f"Open3D保存失败: {e}")
        
        # 方法2: 使用PCL Python库
        if PCL_AVAILABLE:
            try:
                if PCL_TYPE == 'pclpy':
                    # 使用pclpy
                    cloud = pcl.PointCloud.PointXYZI()
                    pcl_conversions.from_ros_msg(self.point_cloud_msg, cloud)
                    pcl.io.save(self.output_path, cloud)
                else:
                    # 使用python-pcl
                    cloud = pcl_conversions.msg_to_pcl(self.point_cloud_msg)
                    pcl.save(cloud, self.output_path, format='pcd')
                
                self.get_logger().info(f'点云已保存到: {self.output_path}')
                return True
            except Exception as e:
                self.get_logger().error(f'PCL保存失败: {str(e)}')
                print(f"PCL保存失败: {e}")
        
        # 如果所有方法都失败
        print("\n错误: 无法保存点云，缺少必要的库")
        print("请安装以下之一:")
        print("  1. pip3 install open3d (推荐)")
        print("  2. pip3 install python-pcl")
        print("  3. pip3 install sensor-msgs")
        return False


def main():
    if len(sys.argv) < 3:
        print("用法: python3 save_pcd_helper.py <topic> <output_path>")
        print("示例: python3 save_pcd_helper.py /Laser_map /path/to/output.pcd")
        sys.exit(1)
    
    topic = sys.argv[1]
    output_path = sys.argv[2]
    
    rclpy.init()
    
    saver = PointCloudSaver(topic, output_path)
    
    # 设置超时（15秒）
    timeout = time.time() + 15.0
    while rclpy.ok() and not saver.received and time.time() < timeout:
        rclpy.spin_once(saver, timeout_sec=0.1)
    
    if not saver.received:
        print("\n错误: 超时，未收到点云数据")
        print(f"话题: {topic}")
        print("\n请检查:")
        print("  1. 话题是否存在: ros2 topic list | grep <topic>")
        print("  2. 话题是否有数据: ros2 topic echo <topic> --once")
        print("  3. 建图程序是否正在运行")
        rclpy.shutdown()
        sys.exit(1)
    
    rclpy.shutdown()
    sys.exit(0)


if __name__ == '__main__':
    main()
