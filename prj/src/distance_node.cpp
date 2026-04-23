#include <cmath>
#include <limits>
#include <ros/ros.h>
#include <std_msgs/Float64.h>
#include <gb_visual_detection_3d_msgs/BoundingBoxes3d.h>

#define HZ 10

class HotshotDistanceNode {
 public:
  HotshotDistanceNode()
      : stable_threshold_(10),
        repeat_count_(0),
        prev_x_(std::numeric_limits<float>::quiet_NaN()),
        prev_y_(std::numeric_limits<float>::quiet_NaN()) {
    pub_x_ = nh_.advertise<std_msgs::Float64>("dis_x", 10);
    pub_y_ = nh_.advertise<std_msgs::Float64>("dis_y", 10);
    sub_ = nh_.subscribe("/darknet_ros_3d/bounding_boxes", 1, &HotshotDistanceNode::callback, this);
  }

  void process() {
    if (latest_boxes_.empty()) {
      return;
    }

    const auto& box = latest_boxes_.front();
    const float current_x = (box.xmin + box.xmax) * 0.5f;
    const float current_y = (box.ymin + box.ymax) * 0.5f;

    if (isSamePoint(current_x, current_y, prev_x_, prev_y_)) {
      ++repeat_count_;
    } else {
      repeat_count_ = 0;
    }

    if (repeat_count_ >= stable_threshold_) {
      publish(-1.0, -1.0);
    } else {
      publish(current_x, current_y);
    }

    prev_x_ = current_x;
    prev_y_ = current_y;
  }

 private:
  void callback(const gb_visual_detection_3d_msgs::BoundingBoxes3d::ConstPtr& msg) {
    latest_boxes_ = msg->bounding_boxes;
  }

  bool isSamePoint(float x1, float y1, float x2, float y2) const {
    if (!std::isfinite(x2) || !std::isfinite(y2)) {
      return false;
    }

    constexpr float kTolerance = 1e-4f;
    return std::fabs(x1 - x2) < kTolerance && std::fabs(y1 - y2) < kTolerance;
  }

  void publish(double x, double y) {
    std_msgs::Float64 msg_x;
    std_msgs::Float64 msg_y;
    msg_x.data = x;
    msg_y.data = y;

    ROS_INFO_THROTTLE(1.0, "Flame target: x=%.3f y=%.3f repeat_count=%d", x, y, repeat_count_);
    pub_x_.publish(msg_x);
    pub_y_.publish(msg_y);
  }

  ros::NodeHandle nh_;
  ros::Publisher pub_x_;
  ros::Publisher pub_y_;
  ros::Subscriber sub_;

  std::vector<gb_visual_detection_3d_msgs::BoundingBox3d> latest_boxes_;
  const int stable_threshold_;
  int repeat_count_;
  float prev_x_;
  float prev_y_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "hotshot_distance_node");
  HotshotDistanceNode node;
  ros::Rate loop_rate(HZ);

  while (ros::ok()) {
    ros::spinOnce();
    node.process();
    loop_rate.sleep();
  }

  return 0;
}
