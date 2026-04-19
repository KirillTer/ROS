// gz_ros1_bridge_node - in-container gz-transport -> ROS1 bridge.
//
// Direct coupling: gz-transport subscriptions run inside the same process
// that publishes to roscpp, so there is no serialization, TCP framing, or
// reconnection layer. The FAST-LIVO2 container uses Gazebo Garden's
// gz-transport12 on loopback; nothing here crosses a host boundary.
//
// Subscribed gz topics (parameterized via ROS params to match whatever
// PX4 spawns the rover as):
//
//   /world/<world>/model/<model>/link/base_link/sensor/imu_sensor/imu
//   /world/<world>/model/<model>/link/base_link/sensor/gpu_lidar_vlp16/scan/points
//   /world/<world>/model/<model>/link/base_link/sensor/camera_front/image
//   /world/<world>/model/<model>/link/base_link/sensor/camera_front/camera_info
//
// Published ROS1 topics (match the rover YAML used by FAST-LIVO2):
//   /rover/imu, /rover/lidar_points, /rover/camera/image_raw,
//   /rover/camera/camera_info

#include <atomic>
#include <cstdint>
#include <string>

#include <ros/ros.h>
#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/PointField.h>

#include <gz/transport/Node.hh>
#include <gz/msgs/camera_info.pb.h>
#include <gz/msgs/image.pb.h>
#include <gz/msgs/imu.pb.h>
#include <gz/msgs/pointcloud_packed.pb.h>

namespace {

ros::Time ConvertStamp(const gz::msgs::Time &t) {
  return ros::Time(static_cast<uint32_t>(t.sec()),
                   static_cast<uint32_t>(t.nsec()));
}

// gz PointCloudPacked Field datatype (0..7 INT8..FLOAT64) ->
// ROS sensor_msgs/PointField datatype (1..8).
inline uint8_t GzToRosFieldType(int gz_type) {
  return static_cast<uint8_t>(gz_type + 1);
}

const char *MapPixelFormat(int gz_enum, int &bpp) {
  // Common PixelFormatType values actually emitted by gz-sim's camera.
  switch (gz_enum) {
    case 1:  bpp = 1; return "mono8";
    case 2:  bpp = 2; return "mono16";
    case 3:  bpp = 3; return "rgb8";
    case 4:  bpp = 4; return "rgba8";
    case 5:  bpp = 4; return "bgra8";
    case 8:  bpp = 3; return "bgr8";
    default: bpp = 3; return "rgb8";
  }
}

struct Frames {
  std::string imu, lidar, camera;
};

class Bridge {
 public:
  Bridge(ros::NodeHandle &nh, const Frames &frames)
      : frames_(frames) {
    pub_imu_     = nh.advertise<sensor_msgs::Imu>        ("/rover/imu",                100);
    pub_points_  = nh.advertise<sensor_msgs::PointCloud2>("/rover/lidar_points",        10);
    pub_image_   = nh.advertise<sensor_msgs::Image>      ("/rover/camera/image_raw",    30);
    pub_caminfo_ = nh.advertise<sensor_msgs::CameraInfo> ("/rover/camera/camera_info",  10);
  }

  bool Subscribe(const std::string &imu_topic,
                 const std::string &lidar_topic,
                 const std::string &image_topic,
                 const std::string &caminfo_topic) {
    if (!gz_node_.Subscribe(imu_topic, &Bridge::OnImu, this)) {
      ROS_ERROR("failed to subscribe IMU: %s", imu_topic.c_str());
      return false;
    }
    if (!gz_node_.Subscribe(lidar_topic, &Bridge::OnPointCloud, this)) {
      ROS_ERROR("failed to subscribe lidar: %s", lidar_topic.c_str());
      return false;
    }
    if (!gz_node_.Subscribe(image_topic, &Bridge::OnImage, this)) {
      ROS_ERROR("failed to subscribe image: %s", image_topic.c_str());
      return false;
    }
    // camera_info is optional: sensor may not publish it until first frame,
    // and FAST-LIVO2 takes intrinsics from YAML anyway.
    gz_node_.Subscribe(caminfo_topic, &Bridge::OnCameraInfo, this);
    ROS_INFO("subscribed to gz topics; bridging to /rover/*");
    return true;
  }

 private:
  void OnImu(const gz::msgs::IMU &proto) {
    sensor_msgs::Imu msg;
    msg.header.stamp = (proto.has_header() && proto.header().has_stamp())
                           ? ConvertStamp(proto.header().stamp())
                           : ros::Time::now();
    msg.header.frame_id = frames_.imu;
    msg.orientation.x = proto.orientation().x();
    msg.orientation.y = proto.orientation().y();
    msg.orientation.z = proto.orientation().z();
    msg.orientation.w = proto.orientation().w();
    msg.angular_velocity.x = proto.angular_velocity().x();
    msg.angular_velocity.y = proto.angular_velocity().y();
    msg.angular_velocity.z = proto.angular_velocity().z();
    msg.linear_acceleration.x = proto.linear_acceleration().x();
    msg.linear_acceleration.y = proto.linear_acceleration().y();
    msg.linear_acceleration.z = proto.linear_acceleration().z();
    msg.orientation_covariance[0] = -1.0;
    msg.angular_velocity_covariance[0] = -1.0;
    msg.linear_acceleration_covariance[0] = -1.0;
    pub_imu_.publish(msg);
  }

  void OnPointCloud(const gz::msgs::PointCloudPacked &proto) {
    sensor_msgs::PointCloud2 msg;
    msg.header.stamp = (proto.has_header() && proto.header().has_stamp())
                           ? ConvertStamp(proto.header().stamp())
                           : ros::Time::now();
    msg.header.frame_id = frames_.lidar;
    msg.height = proto.height();
    msg.width = proto.width();
    msg.is_bigendian = proto.is_bigendian();
    msg.point_step = proto.point_step();
    msg.row_step = proto.row_step();
    msg.is_dense = proto.is_dense();
    msg.fields.reserve(proto.field_size());
    for (int i = 0; i < proto.field_size(); ++i) {
      const auto &f = proto.field(i);
      sensor_msgs::PointField rf;
      rf.name = f.name();
      rf.offset = f.offset();
      rf.count = f.count();
      rf.datatype = GzToRosFieldType(f.datatype());
      msg.fields.push_back(rf);
    }
    const std::string &buf = proto.data();
    msg.data.assign(buf.begin(), buf.end());
    pub_points_.publish(msg);
  }

  void OnImage(const gz::msgs::Image &proto) {
    sensor_msgs::Image msg;
    msg.header.stamp = (proto.has_header() && proto.header().has_stamp())
                           ? ConvertStamp(proto.header().stamp())
                           : ros::Time::now();
    msg.header.frame_id = frames_.camera;
    msg.width = proto.width();
    msg.height = proto.height();
    int bpp = 3;
    msg.encoding = MapPixelFormat(proto.pixel_format_type(), bpp);
    msg.is_bigendian = 0;
    msg.step = msg.width * bpp;
    const std::string &buf = proto.data();
    msg.data.assign(buf.begin(), buf.end());
    pub_image_.publish(msg);
  }

  void OnCameraInfo(const gz::msgs::CameraInfo &proto) {
    sensor_msgs::CameraInfo msg;
    msg.header.stamp = (proto.has_header() && proto.header().has_stamp())
                           ? ConvertStamp(proto.header().stamp())
                           : ros::Time::now();
    msg.header.frame_id = frames_.camera;
    msg.width = proto.width();
    msg.height = proto.height();
    if (proto.has_distortion()) {
      msg.distortion_model = "plumb_bob";
      msg.D.assign(proto.distortion().k().begin(),
                   proto.distortion().k().end());
    }
    if (proto.has_intrinsics() && proto.intrinsics().k_size() == 9) {
      for (int i = 0; i < 9; ++i) msg.K[i] = proto.intrinsics().k(i);
    }
    if (proto.has_projection() && proto.projection().p_size() == 12) {
      for (int i = 0; i < 12; ++i) msg.P[i] = proto.projection().p(i);
    }
    pub_caminfo_.publish(msg);
  }

  gz::transport::Node gz_node_;
  Frames frames_;
  ros::Publisher pub_imu_, pub_points_, pub_image_, pub_caminfo_;
};

}  // namespace

int main(int argc, char **argv) {
  ros::init(argc, argv, "gz_ros1_bridge");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  std::string world, model;
  pnh.param<std::string>("world", world, "rover_livo");
  pnh.param<std::string>("model", model, "rover_ackermann_livo");

  Frames frames;
  pnh.param<std::string>("frame_imu",    frames.imu,    "imu_link");
  pnh.param<std::string>("frame_lidar",  frames.lidar,  "lidar_link");
  pnh.param<std::string>("frame_camera", frames.camera, "camera_link");

  const std::string base = "/world/" + world + "/model/" + model +
                           "/link/base_link/sensor/";
  Bridge bridge(nh, frames);
  if (!bridge.Subscribe(base + "imu_sensor/imu",
                        base + "gpu_lidar_vlp16/scan/points",
                        base + "camera_front/image",
                        base + "camera_front/camera_info")) {
    return 1;
  }

  ros::spin();
  return 0;
}
