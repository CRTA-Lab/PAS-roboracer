#include "waypoint_visualizer.hpp"
#include "raceline_path.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>

#include "geometry_msgs/msg/point.hpp"

WaypointVisualizer::WaypointVisualizer() : Node("waypoint_visualizer_node") {
    this->declare_parameter("waypoints_path", "levine_centerline.csv");
    this->declare_parameter("rviz_waypoints_topic", "/waypoints");
    this->declare_parameter("frame_id", "map");
    this->declare_parameter("color", std::vector<double>{0.0, 0.8, 0.2, 1.0});
    this->declare_parameter("line_width", 0.08);
    this->declare_parameter("velocity_scale", 1.0);

    waypoints_path = resolve_raceline_path(this->get_parameter("waypoints_path").as_string());
    rviz_waypoints_topic = this->get_parameter("rviz_waypoints_topic").as_string();
    frame_id = this->get_parameter("frame_id").as_string();
    color = this->get_parameter("color").as_double_array();
    color.resize(4, 1.0);
    line_width = this->get_parameter("line_width").as_double();
    velocity_scale = this->get_parameter("velocity_scale").as_double();

    // transient_local: late subscribers (Foxglove, RViz) get the line at once; the timer re-publishes it anyway
    // so a bag started later also contains it.
    vis_path_pub = this->create_publisher<visualization_msgs::msg::MarkerArray>(
        rviz_waypoints_topic, rclcpp::QoS(1).transient_local());
    timer_ = this->create_wall_timer(1000ms, std::bind(&WaypointVisualizer::timer_callback, this));

    download_waypoints();
}

void WaypointVisualizer::download_waypoints() {
    std::ifstream file(waypoints_path);
    if (!file.is_open()) {
        RCLCPP_ERROR(this->get_logger(), "Cannot open CSV file: %s", waypoints_path.c_str());
        return;
    }

    std::string line, word;
    bool all_have_v = true;
    std::vector<double> v;
    while (std::getline(file, line)) {
        std::stringstream s(line);
        std::vector<double> cols;
        while (std::getline(s, word, ',')) {
            if (word.find_first_not_of(" \t\r") == std::string::npos) continue;
            try {
                cols.push_back(std::stod(word));
            } catch (const std::exception &) {  // header line or junk
                cols.clear();
                break;
            }
        }
        if (cols.size() < 2) continue;
        waypoints.X.push_back(cols[0]);
        waypoints.Y.push_back(cols[1]);
        if (cols.size() >= 3) {
            v.push_back(cols[2]);
        } else {
            all_have_v = false;
        }
    }
    if (all_have_v && v.size() == waypoints.X.size()) waypoints.V = v;

    RCLCPP_INFO(this->get_logger(), "Loaded %zu waypoints from %s (%s)", waypoints.X.size(), waypoints_path.c_str(),
                waypoints.V.empty() ? "no velocity profile -> single colour" : "velocity profile -> coloured by speed");
}

// blue (slow) -> cyan -> green -> yellow -> red (fast)
static std_msgs::msg::ColorRGBA speed_color(double t) {
    t = 0.125 + 0.75 * std::clamp(t, 0.0, 1.0);  // skip the dark ends of the jet map: pure blue .. pure red
    std_msgs::msg::ColorRGBA c;
    c.r = std::clamp(1.5 - std::abs(4.0 * t - 3.0), 0.0, 1.0);
    c.g = std::clamp(1.5 - std::abs(4.0 * t - 2.0), 0.0, 1.0);
    c.b = std::clamp(1.5 - std::abs(4.0 * t - 1.0), 0.0, 1.0);
    c.a = 1.0;
    return c;
}

void WaypointVisualizer::visualize_points() {
    const size_t n = waypoints.X.size();
    if (n < 2) return;

    visualization_msgs::msg::Marker line;
    line.header.frame_id = frame_id;
    line.header.stamp = this->now();
    line.ns = "raceline";
    line.id = 0;
    line.type = visualization_msgs::msg::Marker::LINE_STRIP;
    line.action = visualization_msgs::msg::Marker::ADD;
    line.pose.orientation.w = 1.0;
    line.scale.x = line_width;
    line.color.r = color[0];
    line.color.g = color[1];
    line.color.b = color[2];
    line.color.a = color[3];

    // close the loop if the last point is near the first one (a lap), not for an open path
    double spacing = 0.0;
    for (size_t i = 0; i + 1 < n; ++i) spacing += std::hypot(waypoints.X[i + 1] - waypoints.X[i], waypoints.Y[i + 1] - waypoints.Y[i]);
    spacing /= (n - 1);
    const bool closed = std::hypot(waypoints.X[n - 1] - waypoints.X[0], waypoints.Y[n - 1] - waypoints.Y[0]) < 5.0 * spacing;

    const bool has_v = !waypoints.V.empty();
    double vmin = 0.0, vmax = 0.0;
    if (has_v) {
        auto mm = std::minmax_element(waypoints.V.begin(), waypoints.V.end());
        vmin = *mm.first * velocity_scale;
        vmax = *mm.second * velocity_scale;
    }
    const double span = vmax - vmin;

    for (size_t k = 0; k < n + (closed ? 1 : 0); ++k) {
        const size_t i = k % n;
        geometry_msgs::msg::Point p;
        p.x = waypoints.X[i];
        p.y = waypoints.Y[i];
        line.points.push_back(p);
        if (has_v) {
            // constant speed profile -> middle of the colour map
            const double t = span > 1e-6 ? (waypoints.V[i] * velocity_scale - vmin) / span : 0.5;
            line.colors.push_back(speed_color(t));
        }
    }

    visualization_msgs::msg::MarkerArray arr;
    arr.markers.push_back(line);

    if (has_v) {
        visualization_msgs::msg::Marker txt;
        txt.header = line.header;
        txt.ns = "raceline";
        txt.id = 1;
        txt.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
        txt.action = visualization_msgs::msg::Marker::ADD;
        txt.pose.position = line.points.front();
        txt.pose.position.z = 0.4;
        txt.pose.orientation.w = 1.0;
        txt.scale.z = 0.25;
        txt.color.r = txt.color.g = txt.color.b = txt.color.a = 1.0;
        char buf[96];
        if (span > 1e-6) {
            std::snprintf(buf, sizeof buf, "v %.1f (blue) .. %.1f (red) m/s", vmin, vmax);
        } else {
            std::snprintf(buf, sizeof buf, "v = %.1f m/s (constant)", vmin);
        }
        txt.text = buf;
        arr.markers.push_back(txt);
    }

    vis_path_pub->publish(arr);
}

void WaypointVisualizer::timer_callback() {
    visualize_points();
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node_ptr = std::make_shared<WaypointVisualizer>();
    rclcpp::spin(node_ptr);
    rclcpp::shutdown();
    return 0;
}
