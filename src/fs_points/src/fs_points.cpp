#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
#include "pcl_conversions/pcl_conversions.h"
#include "FS_Process.h"
#include <signal.h>

class PointCloudPublisher : public rclcpp::Node, public FrameDataListener
{
private:
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_imu_;

public:
  PointCloudPublisher() : Node("point_cloud_publisher")
  {
    pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("points", 10);
    pub_imu_ = this->create_publisher<sensor_msgs::msg::Imu>("imu_raw", 10);
  }

  // 使用 sensor timestamp 進行轉換
  // 假設 imu_t.timestamp 為毫秒（由 FS_Process.cpp 轉換後）
  void notice_imu(fs_lidar_imu_t &imu_t) override
  {
    auto imu_data = sensor_msgs::msg::Imu();
    imu_data.header.frame_id = "map";
    {
      int64_t sec = imu_t.timestamp / 1000;
      uint32_t nsec = (imu_t.timestamp % 1000) * 1000000;
      imu_data.header.stamp = rclcpp::Time(sec, nsec);
    }
    imu_data.linear_acceleration.x = -imu_t.acc_x;
    imu_data.linear_acceleration.y = -imu_t.acc_z;
    imu_data.linear_acceleration.z = -imu_t.acc_y;
    imu_data.angular_velocity.x = -imu_t.gyro_x;
    imu_data.angular_velocity.y = -imu_t.gyro_z;
    imu_data.angular_velocity.z = -imu_t.gyro_y;

    pub_imu_->publish(imu_data);
  }
  
  // 對點雲資料根據 nbVal 決定 timestamp 轉換方式
  void notice_point_cloud(oneFramePoi &poiFrame) override
  {
    pcl::PointCloud<pcl::PointXYZI> cloud;
    for (int i = 0; i < HEIGHT; ++i)
    {
      for (int j = 0; j < WIDTH; ++j)
      {
        const auto &poi = poiFrame[i][j];
        pcl::PointXYZI point;
        point.x = poi.pt3d.x / 100.0f;
        point.y = poi.pt3d.y / 100.0f;
        point.z = poi.pt3d.z / 100.0f;
        point.intensity = poi.reflectivity;
        cloud.points.push_back(point);
      }
    }

    cloud.width = cloud.points.size();
    cloud.height = 1;

    sensor_msgs::msg::PointCloud2 output;
    pcl::toROSMsg(cloud, output);

    const auto &poi = poiFrame[0][0];
    if(poi.nbVal == 0)
    {
      // timestamp 單位為毫秒
      int64_t sec = poi.timestamp / 1000;
      uint32_t nsec = (poi.timestamp % 1000) * 1000000;
      output.header.stamp = rclcpp::Time(sec, nsec);
    }
    else if(poi.nbVal == 1)
    {
      // timestamp 單位為微秒
      int64_t sec = poi.timestamp / 1000000;
      uint32_t nsec = (poi.timestamp % 1000000) * 1000;
      output.header.stamp = rclcpp::Time(sec, nsec);
    }
    output.header.frame_id = "map";
    pub_->publish(output);
  }
  
 };

void SigHandle(int sig)
{
  rclcpp::shutdown();
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<PointCloudPublisher>();
  signal(SIGINT, SigHandle);

  init_processer(node.get());
  link_device(6002, "192.168.137.200", 6001, 3);

  rclcpp::spin(node);
  break_device();
  rclcpp::shutdown();

  return 0;
}


