#ifndef IGN_SIM_POINTCLOUD_TOOL__POINT_CLOUD_CONVERTER_HPP_
#define IGN_SIM_POINTCLOUD_TOOL__POINT_CLOUD_CONVERTER_HPP_

#include <string>
#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
#include "pcl_conversions/pcl_conversions.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

struct PointXYZIRT
{
  PCL_ADD_POINT4D;    // PCL_ADD_POINT4D 宏添加了一个 4D 点（x, y, z, w），它是点云中每个点的基本位置坐标
  PCL_ADD_INTENSITY;  // PCL_ADD_INTENSITY 宏添加了一个表示点强度的字段（通常为激光反射强度）
  uint16_t ring;      // ring 字段用于表示激光扫描环的编号，通常是 16 或 32 等，表示点云采集时激光的来源环
  float time;         // time 字段记录每个点的时间戳，通常用来标记该点云的扫描时间
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW;// 该宏保证该结构体的内存按照 Eigen 库的要求对齐，这是为了提高运算效率，避免内存对齐引起的问题E
};

POINT_CLOUD_REGISTER_POINT_STRUCT(PointXYZIRT, (float, x, x)(float, y, y)(float, z, z)(float, intensity, intensity)(uint16_t, ring, ring)(float, time, time))

namespace ign_sim_pointcloud_tool
{
class PointCloudConverter : public rclcpp::Node
{
public:
  explicit PointCloudConverter(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
private:
  void lidarHandle(const sensor_msgs::msg::PointCloud2::SharedPtr pc_msg);
  template <typename T>
  void publishPoints(const typename pcl::PointCloud<T>::Ptr & new_pc, const sensor_msgs::msg::PointCloud2 & old_msg);

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pcd_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pcd_pub_;

  int n_scan_;
  int horizon_scan_;
  float ang_bottom_;
  float ang_res_y_;
  std::string pcd_topic_;
};
}  // namespace ign_sim_pointcloud_tool

#endif  // IGN_SIM_POINTCLOUD_TOOL__POINT_CLOUD_CONVERTER_HPP_
