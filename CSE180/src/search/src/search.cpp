#include "rclcpp/rclcpp.hpp"
#include "navigation/navigation.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "vision_msgs/msg/detection2_d_array.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include <cmath>
#include <deque>
#include <vector>
#include <algorithm>
#include <chrono>

const double M = 0.6;          // detections closer than this are the same person
const int MIN_HITS = 3;        // people seen only once or twice are treated as false positives
const double MAX_DEPTH = 7.0;  // past this a small AMCL heading error moves the estimate too much
const double MIN_TOP = 1.2;    // top of the box must be at least this high (a chair is ~0.9 m)
const int EDGE = 3;            // boxes cut by the image border are skipped (centre is wrong)
const double JOIN = 2.0 * M;   // when reporting, people closer than this are one person (see final_list)

// start pose (same as the spawn pose / AMCL initial pose of tb4_warehouse.launch.py)
const double START_X = 2.12;
const double START_Y = -21.3;
const double START_YAW = 1.57;

// waypoints in map, chosen on the warehouse map so every open area is within ~6 m
const int NWP = 25;
const double WP[NWP][2] = {
  {2.12, -21.3}, {2.0, -15.0}, {2.0, -7.0},                     // centre aisle
  {11.0, -3.0}, {11.0, -11.0}, {11.0, -19.0}, {11.5, -23.0},     // east aisle + strip behind the low shelf
  {-5.3, -19.0}, {-5.3, -10.0},                                 // second aisle
  {-12.5, -19.0}, {-12.5, -10.0}, {-12.5, 1.0},                 // west aisle
  {-6.5, 2.0}, {0.0, 2.5}, {6.0, 3.0}, {10.0, 6.5},             // middle band
  {10.0, 13.0}, {1.0, 13.5}, {-7.0, 13.5},                      // between the two north racks
  {10.0, 21.0}, {0.0, 21.5}, {-6.0, 20.5},                      // north strip
  {-13.0, 19.0}, {-13.0, 13.0}, {-12.5, 9.0}                    // north-west pocket
};

struct Person
{
  double x, y;
  int n;
};

rclcpp::Node::SharedPtr node;
std::shared_ptr<tf2_ros::Buffer> buffer;
std::shared_ptr<tf2_ros::TransformListener> listener;
rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub;

sensor_msgs::msg::CameraInfo::SharedPtr info;
std::deque<sensor_msgs::msg::Image::SharedPtr> depths;
std::vector<Person> people;

void on_info(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
{
  info = msg;
}

void on_depth(const sensor_msgs::msg::Image::SharedPtr msg)
{
  depths.push_back(msg);
  if(depths.size() > 100)
  {
    depths.pop_front();
  }
}

// depth image taken at the same time as the colour image the detection came from
sensor_msgs::msg::Image::SharedPtr find_depth(const builtin_interfaces::msg::Time & stamp)
{
  rclcpp::Time t(stamp);
  sensor_msgs::msg::Image::SharedPtr best;
  double best_dt = 0.05;
  for(size_t i = 0; i < depths.size(); i++)
  {
    double dt = fabs((rclcpp::Time(depths[i]->header.stamp) - t).seconds());
    if(dt <= best_dt)
    {
      best_dt = dt;
      best = depths[i];
    }
  }
  return best;
}

// depth of the person: lower quartile of the valid depths on the torso (middle 40% of the
// width, 20%-50% down the box). the upper half avoids low things in front of the legs
// (barriers, boxes); the person is the closest thing left in the window, so the lower
// quartile ignores the wall behind (a median picks the wall when the person is seen side-on)
double box_depth(const sensor_msgs::msg::Image::SharedPtr img, double cu, double cv, double w, double h)
{
  int u0 = std::max(0, (int)(cu - 0.2 * w));
  int u1 = std::min((int)img->width - 1, (int)(cu + 0.2 * w));
  int v0 = std::max(0, (int)(cv - 0.3 * h));
  int v1 = std::min((int)img->height - 1, (int)(cv));

  std::vector<float> vals;
  for(int v = v0; v <= v1; v++)
  {
    const float * row = reinterpret_cast<const float *>(&img->data[v * img->step]);
    for(int u = u0; u <= u1; u++)
    {
      if(std::isfinite(row[u]) && row[u] > 0.1)
      {
        vals.push_back(row[u]);
      }
    }
  }
  if(vals.size() < 10)
  {
    return -1.0;
  }
  std::nth_element(vals.begin(), vals.begin() + vals.size() / 4, vals.end());
  return vals[vals.size() / 4];
}

void add_person(double x, double y)
{
  int best = -1;
  double best_d = M;
  for(size_t i = 0; i < people.size(); i++)
  {
    double d = sqrt((people[i].x - x) * (people[i].x - x) + (people[i].y - y) * (people[i].y - y));
    if(d < best_d)
    {
      best_d = d;
      best = i;
    }
  }

  if(best < 0)
  {
    people.push_back({x, y, 1});
    return;
  }

  // running average of all the detections of this person
  Person & p = people[best];
  p.x = (p.x * p.n + x) / (p.n + 1);
  p.y = (p.y * p.n + y) / (p.n + 1);
  p.n++;

  // the average moved: if it is now within M of another person, they are the same one
  for(size_t i = 0; i < people.size(); i++)
  {
    Person & q = people[i];
    if((int)i == best || sqrt((p.x - q.x) * (p.x - q.x) + (p.y - q.y) * (p.y - q.y)) >= M)
    {
      continue;
    }
    p.x = (p.x * p.n + q.x * q.n) / (p.n + q.n);
    p.y = (p.y * p.n + q.y * q.n) / (p.n + q.n);
    p.n += q.n;
    people.erase(people.begin() + i);
    return;
  }

  if(p.n == MIN_HITS)
  {
    RCLCPP_INFO(node->get_logger(), "new person at (%.2f, %.2f)", p.x, p.y);
  }
}

// the people we report. Seen at least MIN_HITS times, and confirmed people closer than
// JOIN are combined (weighted by detections, best observed first). In the open middle of
// the warehouse AMCL can be off by ~0.5 m, so one person seen from two sides can end up
// as two estimates up to ~1 m apart. Cost: two real people closer than JOIN become one.
std::vector<Person> final_list()
{
  std::vector<Person> in, out;
  for(size_t i = 0; i < people.size(); i++)
  {
    if(people[i].n >= MIN_HITS)
    {
      in.push_back(people[i]);
    }
  }
  std::sort(in.begin(), in.end(), [](const Person & a, const Person & b) { return a.n > b.n; });

  for(size_t i = 0; i < in.size(); i++)
  {
    bool joined = false;
    for(size_t j = 0; j < out.size(); j++)
    {
      double d = sqrt((in[i].x - out[j].x) * (in[i].x - out[j].x) + (in[i].y - out[j].y) * (in[i].y - out[j].y));
      if(d < JOIN)
      {
        out[j].x = (out[j].x * out[j].n + in[i].x * in[i].n) / (out[j].n + in[i].n);
        out[j].y = (out[j].y * out[j].n + in[i].y * in[i].n) / (out[j].n + in[i].n);
        out[j].n += in[i].n;
        joined = true;
        break;
      }
    }
    if(!joined)
    {
      out.push_back(in[i]);
    }
  }
  return out;
}

void publish_markers()
{
  visualization_msgs::msg::MarkerArray arr;
  visualization_msgs::msg::Marker clear;
  clear.action = visualization_msgs::msg::Marker::DELETEALL;
  arr.markers.push_back(clear);
  std::vector<Person> found = final_list();
  for(size_t i = 0; i < found.size(); i++)
  {
    visualization_msgs::msg::Marker m;
    m.header.frame_id = "map";
    m.header.stamp = node->now();
    m.ns = "people";
    m.id = i;
    m.type = visualization_msgs::msg::Marker::CYLINDER;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.position.x = found[i].x;
    m.pose.position.y = found[i].y;
    m.pose.position.z = 0.85;
    m.pose.orientation.w = 1.0;
    m.scale.x = 0.5;
    m.scale.y = 0.5;
    m.scale.z = 1.7;
    m.color.r = 1.0;
    m.color.g = 0.2;
    m.color.b = 0.2;
    m.color.a = 0.8;
    arr.markers.push_back(m);

    visualization_msgs::msg::Marker t = m;
    t.ns = "labels";
    t.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    t.pose.position.z = 2.0;
    t.scale.z = 0.5;
    t.color.r = 1.0;
    t.color.g = 1.0;
    t.color.b = 1.0;
    t.color.a = 1.0;
    t.text = "person " + std::to_string(i + 1) + " (" + std::to_string(found[i].n) + ")";
    arr.markers.push_back(t);
  }
  marker_pub->publish(arr);
}

void on_detections(const vision_msgs::msg::Detection2DArray::SharedPtr msg)
{
  if(!info)
  {
    return;
  }
  double fx = info->k[0];
  double cx = info->k[2];
  double fy = info->k[4];
  double cy = info->k[5];

  for(size_t i = 0; i < msg->detections.size(); i++)
  {
    const vision_msgs::msg::Detection2D & det = msg->detections[i];
    if(det.results.empty() || det.results[0].hypothesis.class_id != "person")
    {
      continue;
    }

    sensor_msgs::msg::Image::SharedPtr depth = find_depth(msg->header.stamp);
    if(!depth)
    {
      RCLCPP_DEBUG(node->get_logger(), "skip: no depth image for this detection");
      continue;
    }

    double u = det.bbox.center.position.x;
    double v = det.bbox.center.position.y;
    double w = det.bbox.size_x;
    double h = det.bbox.size_y;
    if(u - w / 2.0 < EDGE || u + w / 2.0 > info->width - EDGE)
    {
      RCLCPP_DEBUG(node->get_logger(), "skip: box touches the image border");
      continue;
    }
    double d = box_depth(depth, u, v, w, h);
    if(d <= 0.0 || d > MAX_DEPTH)
    {
      RCLCPP_DEBUG(node->get_logger(), "skip: depth %.2f out of range", d);
      continue;
    }

    // pinhole model: pixel (u, v) at depth d -> point in the camera optical frame
    geometry_msgs::msg::PointStamped pc, pm;
    pc.header = msg->header;
    pc.point.x = (u - cx) * d / fx;
    pc.point.y = (v - cy) * d / fy;
    pc.point.z = d;
    geometry_msgs::msg::PointStamped top_c, top_m;
    top_c = pc;
    top_c.point.y = (v - h / 2.0 - cy) * d / fy;

    // camera -> map at the time the image was taken (robot may be turning)
    try
    {
      geometry_msgs::msg::TransformStamped t =
          buffer->lookupTransform("map", msg->header.frame_id, msg->header.stamp);
      tf2::doTransform(pc, pm, t);
      tf2::doTransform(top_c, top_m, t);
    }
    catch(tf2::TransformException & ex)
    {
      RCLCPP_WARN(node->get_logger(), "TF lookup failed: %s", ex.what());
      continue;
    }

    RCLCPP_DEBUG(node->get_logger(), "det score %.2f d %.2f -> map (%.2f, %.2f) top z %.2f",
                 det.results[0].hypothesis.score, d, pm.point.x, pm.point.y, top_m.point.z);
    if(top_m.point.z < MIN_TOP)
    {
      continue;
    }
    add_person(pm.point.x, pm.point.y);
  }
  publish_markers();
}

geometry_msgs::msg::Pose::SharedPtr make_pose(double x, double y, double yaw)
{
  geometry_msgs::msg::Pose::SharedPtr p = std::make_shared<geometry_msgs::msg::Pose>();
  p->position.x = x;
  p->position.y = y;
  p->orientation.z = sin(yaw / 2.0);
  p->orientation.w = cos(yaw / 2.0);
  return p;
}

// keeps our own node spinning while the navigator works
void wait_for(Navigator & navigator)
{
  while(!navigator.IsTaskComplete())
  {
    rclcpp::spin_some(node);
  }
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  node = rclcpp::Node::make_shared("search");
  buffer = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  listener = std::make_shared<tf2_ros::TransformListener>(*buffer);
  marker_pub = node->create_publisher<visualization_msgs::msg::MarkerArray>("people_markers", 10);
  auto sub_det = node->create_subscription<vision_msgs::msg::Detection2DArray>(
      "detections", 10, &on_detections);
  auto sub_depth = node->create_subscription<sensor_msgs::msg::Image>(
      "rgbd_camera/depth_image", 10, &on_depth);
  auto sub_info = node->create_subscription<sensor_msgs::msg::CameraInfo>(
      "rgbd_camera/camera_info", 10, &on_info);

  // wait until AMCL is up and publishing map->odom, otherwise the initial pose
  // sent by the navigator can be lost and WaitUntilNav2Active never returns
  RCLCPP_INFO(node->get_logger(), "waiting for the map -> base_link transform");
  while(rclcpp::ok() && !buffer->canTransform("map", "base_link", tf2::TimePointZero))
  {
    rclcpp::spin_some(node);
    rclcpp::sleep_for(std::chrono::milliseconds(200));
  }

  Navigator navigator(true, false);
  navigator.SetInitialPose(make_pose(START_X, START_Y, START_YAW));
  navigator.WaitUntilNav2Active();

  for(int i = 0; i < NWP; i++)
  {
    RCLCPP_INFO(node->get_logger(), "waypoint %d/%d: (%.2f, %.2f)", i + 1, NWP, WP[i][0], WP[i][1]);
    if(navigator.GoToPose(make_pose(WP[i][0], WP[i][1], 0.0)))
    {
      wait_for(navigator);
    }
    if(navigator.GetResult() != rclcpp_action::ResultCode::SUCCEEDED)
    {
      RCLCPP_WARN(node->get_logger(), "could not reach waypoint %d, looking around anyway", i + 1);
    }
    if(navigator.Spin(2.0 * M_PI))
    {
      wait_for(navigator);
    }
  }

  RCLCPP_INFO(node->get_logger(), "search done, going back to the start");
  if(navigator.GoToPose(make_pose(START_X, START_Y, START_YAW)))
  {
    wait_for(navigator);
  }

  std::vector<Person> found = final_list();
  RCLCPP_INFO(node->get_logger(), "people found: %zu", found.size());
  for(size_t i = 0; i < found.size(); i++)
  {
    RCLCPP_INFO(node->get_logger(), "  person %zu: (%.2f, %.2f) from %d detections",
                i + 1, found[i].x, found[i].y, found[i].n);
  }
  for(size_t i = 0; i < people.size(); i++)
  {
    RCLCPP_DEBUG(node->get_logger(), "  tracked: (%.2f, %.2f) n=%d", people[i].x, people[i].y, people[i].n);
  }
  publish_markers();

  listener.reset();
  buffer.reset();
  marker_pub.reset();
  node.reset();
  rclcpp::shutdown();
  return 0;
}
