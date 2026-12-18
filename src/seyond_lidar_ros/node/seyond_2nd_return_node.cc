/**
 * seyond_2nd_return_node
 *
 * The seyond driver does not publish 2nd returns (dual-return mode) as separate
 * points. Instead each 1st-return point carries
 *   has_2nd_return   (uint8)  1 if the beam also has a 2nd return
 *   dist_2nd_return  (float)  signed range of the 2nd return minus range of the 1st, in m
 *
 * This node subscribes to that pointcloud and publishes the 2nd returns as an
 * additional pointcloud. Each 2nd return is placed on the ray from the sensor
 * origin through its 1st return:  p2 = p1 + dist_2nd_return * (p1 - o) / |p1 - o|
 *
 * All other fields (intensity, timestamp, scan_id, ...) are copied from the 1st
 * return. Note that the intensity of the 2nd return itself is not available.
 *
 * Accuracy: the SDK applies a small range-dependent xyz correction that cannot be
 * reproduced from the range difference alone. Measured on a Robin W dual-return
 * recording the reconstruction error is ~1 mm median, < 4 mm p99, 5.4 cm max.
 *
 * Parameters:
 *   ~input_topic   (string, default /seyond_points)
 *   ~output_topic  (string, default /seyond_points_2nd_return)
 *   ~sensor_origin (double[3], default [0, 0, 0]) sensor origin in the cloud frame.
 *                  Only needs to be set if the driver's transform_enable is used.
 */

#include <pcl/point_cloud.h>
#include <pcl_conversions/pcl_conversions.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>

#include <cmath>
#include <string>
#include <vector>

#include "src/driver/point_types.h"

class SecondReturnNode {
 public:
  explicit SecondReturnNode(ros::NodeHandle &nh, ros::NodeHandle &pnh) {
    std::string input_topic, output_topic;
    pnh.param<std::string>("input_topic", input_topic, "/seyond_points");
    pnh.param<std::string>("output_topic", output_topic, "/seyond_points_2nd_return");
    std::vector<double> origin;
    pnh.param<std::vector<double>>("sensor_origin", origin, {0.0, 0.0, 0.0});
    if (origin.size() != 3) {
      ROS_WARN("~sensor_origin must have 3 elements, using [0, 0, 0]");
      origin = {0.0, 0.0, 0.0};
    }
    ox_ = static_cast<float>(origin[0]);
    oy_ = static_cast<float>(origin[1]);
    oz_ = static_cast<float>(origin[2]);

    pub_ = nh.advertise<sensor_msgs::PointCloud2>(output_topic, 10);
    sub_ = nh.subscribe(input_topic, 10, &SecondReturnNode::callback, this);
    ROS_INFO("seyond_2nd_return_node: %s -> %s", input_topic.c_str(), output_topic.c_str());
  }

 private:
  void callback(const sensor_msgs::PointCloud2ConstPtr &msg) {
    if (!checked_fields_) {
      checked_fields_ = true;
      bool has_flag = false, has_dist = false;
      for (const auto &f : msg->fields) {
        has_flag |= f.name == "has_2nd_return";
        has_dist |= f.name == "dist_2nd_return";
      }
      if (!has_flag || !has_dist) {
        ROS_ERROR("input cloud has no 'has_2nd_return'/'dist_2nd_return' fields, "
                  "is the seyond driver built with PointXYZIT and a recent version?");
      }
    }
    if (pub_.getNumSubscribers() == 0) {
      return;
    }

    pcl::PointCloud<seyond::PointXYZIT> in;
    pcl::fromROSMsg(*msg, in);

    pcl::PointCloud<seyond::PointXYZIT> out;
    out.points.reserve(in.points.size() / 16);
    for (const auto &p : in.points) {
      if (!p.has_2nd_return) {
        continue;
      }
      const float dx = p.x - ox_, dy = p.y - oy_, dz = p.z - oz_;
      const float r1 = std::sqrt(dx * dx + dy * dy + dz * dz);
      if (r1 <= 0.0f) {
        continue;
      }
      const float k = p.dist_2nd_return / r1;
      seyond::PointXYZIT q = p;
      q.x = p.x + dx * k;
      q.y = p.y + dy * k;
      q.z = p.z + dz * k;
      out.points.push_back(q);
    }
    out.width = out.points.size();
    out.height = 1;
    out.is_dense = true;

    sensor_msgs::PointCloud2 out_msg;
    pcl::toROSMsg(out, out_msg);
    out_msg.header = msg->header;
    pub_.publish(out_msg);
  }

  ros::Publisher pub_;
  ros::Subscriber sub_;
  float ox_{0.0f}, oy_{0.0f}, oz_{0.0f};
  bool checked_fields_{false};
};

int main(int argc, char **argv) {
  ros::init(argc, argv, "seyond_2nd_return_node");
  ros::NodeHandle nh, pnh("~");
  SecondReturnNode node(nh, pnh);
  ros::spin();
  return 0;
}
