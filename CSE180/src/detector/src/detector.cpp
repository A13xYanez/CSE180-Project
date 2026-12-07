#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "vision_msgs/msg/detection2_d_array.hpp"
#include "cv_bridge/cv_bridge.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include <opencv2/opencv.hpp>
#include <opencv2/dnn.hpp>
#include <vector>
#include <string>
#include <chrono>

// YOLOv4-tiny trained on COCO, class 0 is "person"
const int PERSON = 0;
const int NET_SIZE = 608;
const double NMS = 0.4;

rclcpp::Node::SharedPtr node;
rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr pub;
cv::dnn::Net net;
std::vector<std::string> out_names;
double CONF = 0.4;
sensor_msgs::msg::Image::SharedPtr latest;

// only keep the newest frame, the network is slower than the camera (10 Hz)
void on_image(const sensor_msgs::msg::Image::SharedPtr msg)
{
  latest = msg;
}

// runs the network at a few frames per second on the newest frame
void tick()
{
  if(!latest)
  {
    return;
  }
  sensor_msgs::msg::Image::SharedPtr msg = latest;
  latest.reset();

  cv::Mat img;
  try
  {
    img = cv_bridge::toCvCopy(msg, "bgr8")->image;
  }
  catch(cv_bridge::Exception & ex)
  {
    RCLCPP_WARN(node->get_logger(), "cv_bridge: %s", ex.what());
    return;
  }

  cv::Mat blob = cv::dnn::blobFromImage(img, 1.0 / 255.0, cv::Size(NET_SIZE, NET_SIZE),
                                        cv::Scalar(), true, false);
  net.setInput(blob);
  std::vector<cv::Mat> outs;
  net.forward(outs, out_names);

  // each row: cx, cy, w, h (0..1), objectness, then one score per class
  std::vector<cv::Rect> boxes;
  std::vector<float> scores;
  for(size_t k = 0; k < outs.size(); k++)
  {
    for(int i = 0; i < outs[k].rows; i++)
    {
      const float * row = outs[k].ptr<float>(i);
      float score = row[5 + PERSON];
      if(score > CONF)
      {
        int w = (int)(row[2] * img.cols);
        int h = (int)(row[3] * img.rows);
        int x = (int)(row[0] * img.cols) - w / 2;
        int y = (int)(row[1] * img.rows) - h / 2;
        boxes.push_back(cv::Rect(x, y, w, h));
        scores.push_back(score);
      }
    }
  }

  std::vector<int> keep;
  cv::dnn::NMSBoxes(boxes, scores, CONF, NMS, keep);

  vision_msgs::msg::Detection2DArray out;
  out.header = msg->header;
  for(size_t j = 0; j < keep.size(); j++)
  {
    cv::Rect b = boxes[keep[j]] & cv::Rect(0, 0, img.cols, img.rows);
    if(b.width <= 0 || b.height <= 0)
    {
      continue;
    }
    vision_msgs::msg::Detection2D d;
    d.header = msg->header;
    d.bbox.center.position.x = b.x + b.width / 2.0;
    d.bbox.center.position.y = b.y + b.height / 2.0;
    d.bbox.size_x = b.width;
    d.bbox.size_y = b.height;
    vision_msgs::msg::ObjectHypothesisWithPose hyp;
    hyp.hypothesis.class_id = "person";
    hyp.hypothesis.score = scores[keep[j]];
    d.results.push_back(hyp);
    out.detections.push_back(d);
  }
  pub->publish(out);
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  node = rclcpp::Node::make_shared("detector");
  CONF = node->declare_parameter("threshold", 0.4);

  std::string dir = ament_index_cpp::get_package_share_directory("detector") + "/models/";
  net = cv::dnn::readNetFromDarknet(dir + "yolov4-tiny.cfg", dir + "yolov4-tiny.weights");
  out_names = net.getUnconnectedOutLayersNames();
  RCLCPP_INFO(node->get_logger(), "loaded YOLOv4-tiny, person threshold %.2f", CONF);

  pub = node->create_publisher<vision_msgs::msg::Detection2DArray>("detections", 10);
  auto sub = node->create_subscription<sensor_msgs::msg::Image>(
      "rgbd_camera/image", rclcpp::SensorDataQoS(), &on_image);
  auto timer = node->create_wall_timer(std::chrono::milliseconds(200), &tick);
  rclcpp::spin(node);
  pub.reset();
  node.reset();
  rclcpp::shutdown();
  return 0;
}
