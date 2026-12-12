#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/color_rgba.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

using namespace std::chrono_literals;

// Publishes the raceline from a CSV (x, y[, v]) as one LINE_STRIP marker.
//   x, y     -> single-coloured line (parameter `color`)
//   x, y, v  -> line coloured by speed, blue (slow) -> red (fast), plus a text legend with the range
class WaypointVisualizer : public rclcpp::Node {
   public:
    WaypointVisualizer();

   private:
    struct csvFileData {
        std::vector<double> X;
        std::vector<double> Y;
        std::vector<double> V;  // empty when the CSV has no velocity column
    };

    std::string waypoints_path;
    std::string rviz_waypoints_topic;
    std::string frame_id;
    std::vector<double> color;  // RGBA 0..1, used without velocity information
    double line_width;
    double velocity_scale;      // multiply v (e.g. pure_pursuit's velocity_percentage)

    csvFileData waypoints;

    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr vis_path_pub;
    rclcpp::TimerBase::SharedPtr timer_;

    void download_waypoints();
    void visualize_points();
    void timer_callback();
};
