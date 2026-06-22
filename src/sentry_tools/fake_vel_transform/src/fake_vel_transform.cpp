#include "fake_vel_transform/fake_vel_transform.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace fake_vel_transform
{
constexpr double EPSILON = 1e-5;
constexpr double CONTROLLER_TIMEOUT = 0.5;  //  控制器超时

FakeVelTransform::FakeVelTransform(const rclcpp::NodeOptions & options) : Node("fake_vel_transform", options)
{
  RCLCPP_INFO(get_logger(), "Start FakeVelTransform!");
  //  声明
  this->declare_parameter<std::string>("robot_base_frame",      "gimbal_link");
  this->declare_parameter<std::string>("fake_robot_base_frame", "gimbal_link_fake");
  this->declare_parameter<std::string>("odom_topic",            "odom");
  this->declare_parameter<std::string>("local_plan_topic",      "local_plan");
  this->declare_parameter<std::string>("cmd_spin_topic",        "cmd_spin");
  this->declare_parameter<std::string>("input_cmd_vel_topic",   "");
  this->declare_parameter<std::string>("output_cmd_vel_topic",  "");
  this->declare_parameter<float>("init_spin_speed", 0.0);
  //  获取
  this->get_parameter("robot_base_frame",       robot_base_frame_);
  this->get_parameter("fake_robot_base_frame",  fake_robot_base_frame_);
  this->get_parameter("odom_topic",             odom_topic_);
  this->get_parameter("local_plan_topic",       local_plan_topic_);
  this->get_parameter("cmd_spin_topic",         cmd_spin_topic_);
  this->get_parameter("input_cmd_vel_topic",    input_cmd_vel_topic_);
  this->get_parameter("output_cmd_vel_topic",   output_cmd_vel_topic_);
  this->get_parameter("init_spin_speed",        spin_speed_);

  tf_broadcaster_       = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  cmd_vel_chassis_pub_  = this->create_publisher<geometry_msgs::msg::Twist>(output_cmd_vel_topic_, 1);
  cmd_spin_sub_         = this->create_subscription<example_interfaces::msg::Float32>(cmd_spin_topic_, 1, std::bind(&FakeVelTransform::cmdSpinCallback, this, std::placeholders::_1));
  cmd_vel_sub_          = this->create_subscription<geometry_msgs::msg::Twist>(input_cmd_vel_topic_, 10,std::bind(&FakeVelTransform::cmdVelCallback, this, std::placeholders::_1));
  odom_sub_filter_.subscribe(this, odom_topic_);
  odom_sub_filter_.registerCallback(std::bind(&FakeVelTransform::odometryCallback, this, std::placeholders::_1));
  local_plan_sub_filter_.subscribe(this, local_plan_topic_);
  local_plan_sub_filter_.registerCallback(std::bind(&FakeVelTransform::localPlanCallback, this, std::placeholders::_1));

  //  在Navigation2 Humble release中，速度由控制器发布，不带时间戳。
  //  我们认为速度与local_plan同时发布。
  //  因此，我们使用ApproximateTime策略来同步‘ cmd_vel ’和‘ odometry ’。
  sync_ = std::make_unique<message_filters::Synchronizer<SyncPolicy>>(SyncPolicy(100), odom_sub_filter_, local_plan_sub_filter_);
  sync_->registerCallback(std::bind(&FakeVelTransform::syncCallback, this, std::placeholders::_1, std::placeholders::_2));
  // 50Hz计时器发送转换从‘ robot_base_frame ’到‘ fake_robot_base_frame ’
  timer_ = this->create_wall_timer(std::chrono::milliseconds(20), std::bind(&FakeVelTransform::publishTransform, this));
}
//  旋转速度回调
void FakeVelTransform::cmdSpinCallback(const example_interfaces::msg::Float32::SharedPtr msg)
{
  spin_speed_ = msg->data;
}
//  里程计回调
void FakeVelTransform::odometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr & msg)
{
  //  注意：没有与local_plan同步
  if ((rclcpp::Clock().now() - last_controller_activate_time_).seconds() > CONTROLLER_TIMEOUT) 
  {
    current_robot_base_angle_ = tf2::getYaw(msg->pose.pose.orientation);
  }
}
//  移动速度回调
void FakeVelTransform::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
  const bool is_zero_vel = std::abs(msg->linear.x) < EPSILON && std::abs(msg->linear.y) < EPSILON && std::abs(msg->angular.z) < EPSILON;
  if (is_zero_vel ||(rclcpp::Clock().now() - last_controller_activate_time_).seconds() > CONTROLLER_TIMEOUT) 
  {
    //  如果接收到的速度不能同步，直接发布
    auto aft_tf_vel = transformVelocity(msg, current_robot_base_angle_);
    cmd_vel_chassis_pub_->publish(aft_tf_vel);
  } 
  else 
  {
    latest_cmd_vel_ = msg;
  }
}
//  局部路径回调
void FakeVelTransform::localPlanCallback(const nav_msgs::msg::Path::ConstSharedPtr & /*msg*/)
{
  //  考虑nav2_controller_server在接收到local_plan时被激活
  last_controller_activate_time_ = rclcpp::Clock().now();
}
//  时钟同步回调
void FakeVelTransform::syncCallback(const nav_msgs::msg::Odometry::ConstSharedPtr & odom_msg,const nav_msgs::msg::Path::ConstSharedPtr & /*local_plan_msg*/)
{
  std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
  geometry_msgs::msg::Twist::SharedPtr current_cmd_vel;
  {
    if (!latest_cmd_vel_) 
    {
      return;
    }
    current_cmd_vel = latest_cmd_vel_;
  }

  current_robot_base_angle_ = tf2::getYaw(odom_msg->pose.pose.orientation);
  float yaw_diff = current_robot_base_angle_;
  geometry_msgs::msg::Twist aft_tf_vel = transformVelocity(current_cmd_vel, yaw_diff);
  cmd_vel_chassis_pub_->publish(aft_tf_vel);
}
//  发布变换
void FakeVelTransform::publishTransform()
{
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp    = this->get_clock()->now();
  t.header.frame_id = robot_base_frame_;
  t.child_frame_id  = fake_robot_base_frame_;
  tf2::Quaternion q;
  q.setRPY(0, 0, -current_robot_base_angle_);
  t.transform.rotation = tf2::toMsg(q);
  tf_broadcaster_->sendTransform(t);
}
//  速度转换
geometry_msgs::msg::Twist FakeVelTransform::transformVelocity(const geometry_msgs::msg::Twist::SharedPtr & twist, float yaw_diff)
{
  geometry_msgs::msg::Twist aft_tf_vel;
  aft_tf_vel.angular.z  =   twist->angular.z + spin_speed_;
  aft_tf_vel.linear.x   =   twist->linear.x * cos(yaw_diff) + twist->linear.y * sin(yaw_diff);
  aft_tf_vel.linear.y   =  -twist->linear.x * sin(yaw_diff) + twist->linear.y * cos(yaw_diff);

  return aft_tf_vel;
}

}  // namespace fake_vel_transform
//  注册话题
#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(fake_vel_transform::FakeVelTransform)
