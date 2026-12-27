#include "legged_robot_mpc_controller/perception/ros_conversions.hpp"

#include <array>
#include <cstring>
#include <stdexcept>

#include <sensor_msgs/point_cloud2_iterator.hpp>

namespace legged_robot_mpc_controller::perception {

sensor_msgs::msg::PointCloud2 toLivoxCloud(const std::vector<Eigen::Vector3f>& points,
                                           const std::vector<double>& timestampsNs, const std_msgs::msg::Header& header,
                                           float intensity) {
  if (timestampsNs.size() != points.size()) throw std::invalid_argument("toLivoxCloud: one timestamp per point");
  sensor_msgs::msg::PointCloud2 msg;
  msg.header = header;
  msg.height = 1;
  msg.width = static_cast<uint32_t>(points.size());
  msg.is_bigendian = false;
  msg.is_dense = true;
  auto add = [&](const std::string& name, uint32_t offset, uint8_t type) {
    sensor_msgs::msg::PointField f;
    f.name = name;
    f.offset = offset;
    f.datatype = type;
    f.count = 1;
    msg.fields.push_back(f);
  };
  add("x", 0, sensor_msgs::msg::PointField::FLOAT32);
  add("y", 4, sensor_msgs::msg::PointField::FLOAT32);
  add("z", 8, sensor_msgs::msg::PointField::FLOAT32);
  add("intensity", 12, sensor_msgs::msg::PointField::FLOAT32);
  add("tag", 16, sensor_msgs::msg::PointField::UINT8);
  add("line", 17, sensor_msgs::msg::PointField::UINT8);
  add("timestamp", 18, sensor_msgs::msg::PointField::FLOAT64);
  msg.point_step = 26;
  msg.row_step = msg.point_step * msg.width;
  msg.data.assign(static_cast<std::size_t>(msg.row_step), 0);
  for (std::size_t k = 0; k < points.size(); ++k) {
    uint8_t* p = msg.data.data() + k * msg.point_step;
    std::memcpy(p, points[k].data(), 12);
    std::memcpy(p + 12, &intensity, 4);
    std::memcpy(p + 18, &timestampsNs[k], 8);
  }
  return msg;
}

CloudPoints readCloud(const sensor_msgs::msg::PointCloud2& cloud) {
  CloudPoints out;
  const std::size_t n = static_cast<std::size_t>(cloud.width) * cloud.height;
  out.xyz.reserve(n);
  out.time.reserve(n);
  const double stamp = cloud.header.stamp.sec + 1e-9 * cloud.header.stamp.nanosec;
  const sensor_msgs::msg::PointField* timeField = nullptr;
  for (const auto& f : cloud.fields) {
    if ((f.name == "timestamp" && f.datatype == sensor_msgs::msg::PointField::FLOAT64) ||
        (f.name == "time" && f.datatype == sensor_msgs::msg::PointField::FLOAT32) ||
        (f.name == "t" && f.datatype == sensor_msgs::msg::PointField::UINT32)) {
      timeField = &f;
    }
  }
  sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
  for (std::size_t k = 0; k < n; ++k, ++x, ++y, ++z) {
    if (!std::isfinite(*x) || !std::isfinite(*y) || !std::isfinite(*z)) continue;
    out.xyz.emplace_back(*x, *y, *z);
    double t = stamp;
    if (timeField) {
      const uint8_t* p = cloud.data.data() + k * cloud.point_step + timeField->offset;
      if (timeField->datatype == sensor_msgs::msg::PointField::FLOAT64) {
        double v;
        std::memcpy(&v, p, 8);
        t = 1e-9 * v;
      } else if (timeField->datatype == sensor_msgs::msg::PointField::FLOAT32) {
        float v;
        std::memcpy(&v, p, 4);
        t = stamp + v;
      } else {
        uint32_t v;
        std::memcpy(&v, p, 4);
        t = stamp + 1e-9 * v;
      }
    }
    out.time.push_back(t);
  }
  out.perPointTime = timeField != nullptr;
  return out;
}

std_msgs::msg::ColorRGBA rslColor(int id, float alpha) {
  static const std::array<std::array<float, 3>, 7> kColors{{{0.0000f, 0.4470f, 0.7410f},
                                                            {0.8500f, 0.3250f, 0.0980f},
                                                            {0.9290f, 0.6940f, 0.1250f},
                                                            {0.4940f, 0.1840f, 0.5560f},
                                                            {0.4660f, 0.6740f, 0.1880f},
                                                            {0.6350f, 0.0780f, 0.1840f},
                                                            {0.2500f, 0.2500f, 0.2500f}}};
  const auto& rgb = kColors[static_cast<std::size_t>(((id % 7) + 7) % 7)];
  std_msgs::msg::ColorRGBA c;
  c.r = rgb[0];
  c.g = rgb[1];
  c.b = rgb[2];
  c.a = alpha;
  return c;
}

visualization_msgs::msg::MarkerArray regionMarkers(const std::vector<PlanarRegion>& regions,
                                                   const std::vector<int>& colors, const std_msgs::msg::Header& header,
                                                   double lineWidth, bool insets, double lift) {
  visualization_msgs::msg::MarkerArray array;
  visualization_msgs::msg::Marker clear;
  clear.header = header;
  clear.action = visualization_msgs::msg::Marker::DELETEALL;
  array.markers.push_back(clear);
  int id = 0;
  for (std::size_t r = 0; r < regions.size(); ++r) {
    const auto& polygons = insets ? regions[r].insets : regions[r].boundary;
    for (const auto& polygon : polygons) {
      if (polygon.size() < 2) continue;
      visualization_msgs::msg::Marker line;
      line.header = header;
      line.ns = insets ? "insets" : "boundaries";
      line.id = id++;
      line.type = visualization_msgs::msg::Marker::LINE_STRIP;
      line.action = visualization_msgs::msg::Marker::ADD;
      line.pose.orientation.w = 1.0;
      line.scale.x = lineWidth;
      line.color = rslColor(r < colors.size() ? colors[r] : static_cast<int>(r));
      for (std::size_t k = 0; k <= polygon.size(); ++k) {  // closed: the first point again
        const Eigen::Vector3d& p = polygon[k % polygon.size()];
        geometry_msgs::msg::Point q;
        q.x = p.x();
        q.y = p.y();
        q.z = p.z() + lift;
        line.points.push_back(q);
      }
      array.markers.push_back(line);
    }
  }
  return array;
}

}  // namespace legged_robot_mpc_controller::perception
