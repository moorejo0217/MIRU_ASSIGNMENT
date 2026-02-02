#include "rclcpp/rclcpp.hpp"
#include <string>
#include <vector>
#include "sensor_msgs/msg/laser_scan.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include <math.h>

class ReactiveFollowGap : public rclcpp::Node {

public:
    ReactiveFollowGap() : Node("reactive_node")
    {
        drive_publisher_ = this->create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(
            "/drive", 10
        );
        scan_subscriber_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan", 10, 
            std::bind(&ReactiveFollowGap::scanCallback, this, std::placeholders::_1)
        );
        marker_publisher_ = this->create_publisher<sensor_msgs::msg::LaserScan>(
            "/best_point_marker", 10
        );
        processed_publisher_ = this->create_publisher<sensor_msgs::msg::LaserScan>(
            "/processed_lidar", 10
        );
        
        RCLCPP_INFO(this->get_logger(), "Reactive Follow Gap node initialized - Corner optimized");
    }

private:
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_subscriber_;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr processed_publisher_;
    rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr drive_publisher_;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr marker_publisher_;

    void applyMovingAverageFilter(float* scan_array)
    {   
        float averaged[1080];
        for (int i = 0; i < 1080; i++) {
            int cnt = 0;
            averaged[i] = 0.0;
            for (int j = i - 2; j <= i + 2; j++) {
                if (j < 0 || j >= 1080) {
                    continue;
                }
                if (std::isnan(scan_array[j]) || std::isinf(scan_array[j])) {
                    continue;
                }
                averaged[i] += scan_array[j];
                cnt++;
            }
            averaged[i] /= cnt;
            if (averaged[i] > 2.0) {
                scan_array[i] = 2.0;
            } 
            else {
                scan_array[i] = averaged[i];
            }
        }
        return;
    }

    void findLargestGap(float* scan_array, int* gap_indices)
    {   
        int largest_start = 0;
        int largest_end = 0;
        int largest_length = 0;
        int step = 0;
        
        for (int i = 300; i < 780; i += step) { 
            if (scan_array[i] < 2.0) {
                step = 1;
                continue;
            }
            else
                step = 0;
            
            do {
                step++;
            } while (i + step < 780 && scan_array[i + step] >= 2.0 &&
                     scan_array[i + step] - scan_array[i + step - 1] < 0.08 &&
                     scan_array[i + step] - scan_array[i + step - 1] > -0.08);
            
            if (step > largest_length) {
                largest_length = step;
                largest_start = i;
                largest_end = i + step - 1;
            }
        }
        
        *gap_indices = largest_start;
        *(gap_indices + 1) = largest_end;
        return;
    }

    void selectBestPoint(float* scan_array, int* gap_indices)
    {   
        int gap_start = *gap_indices;
        int gap_end = *(gap_indices + 1);
        int max_range_start = 0;
        int max_range_end = 0;

        int selected_point = gap_start;
        
        for (int i = gap_start; i <= gap_end; i++) {
            if (scan_array[i] == 2.0) {
                if (max_range_start == 0) {
                    max_range_start = i; 
                }
                max_range_end = i;
                continue;
            }
            else {
                selected_point = (gap_start + gap_end) / 2;
            }
        }
        
        if (max_range_end - max_range_start > 0) {
            selected_point = (max_range_start + max_range_end) / 2;
        }
        
        *(gap_indices + 2) = selected_point;
        return;
    }

    void scanCallback(const sensor_msgs::msg::LaserScan::ConstSharedPtr scan_data) 
    {   
        int gap_info[3] = {0, 0, 0};
        std::vector<float> range_copy = scan_data->ranges;
        float* range_array = range_copy.data();
        
        // Preprocess scan data
        applyMovingAverageFilter(range_array);
        
        // Find closest obstacle
        float closest_dist = 100;
        int closest_idx = 0;
        for (int i = 150; i < 930; i++) {
            if (range_array[i] < closest_dist) {
                closest_dist = range_array[i];
                closest_idx = i;
            }
        }
        
        // Create safety bubble
        float bubble_size = 0.45;
        float obstacle_distance = range_array[closest_idx];
        float bubble_angle = atan2(bubble_size, obstacle_distance);
        int bubble_range = (bubble_angle / scan_data->angle_increment);
        
        for (int i = closest_idx - bubble_range; i <= closest_idx + bubble_range; i++) {
            if (i < 180 || i >= 900) {
                continue;
            }
            range_array[i] = 0.0;
        }    

        // Find largest gap
        findLargestGap(range_array, gap_info);

        // Select best point
        selectBestPoint(range_array, gap_info);
        int target_idx = *(gap_info + 2);
        float steering = (target_idx / 4.0 - 135.0) * (M_PI / 180.0);

        // Publish processed scan
        auto processed = sensor_msgs::msg::LaserScan();
        processed.header = scan_data->header;
        processed.angle_min = scan_data->angle_min;
        processed.angle_max = scan_data->angle_max;
        processed.angle_increment = scan_data->angle_increment;
        processed.time_increment = scan_data->time_increment;
        processed.scan_time = scan_data->scan_time;
        processed.range_min = scan_data->range_min;
        processed.range_max = scan_data->range_max;
        processed.ranges = std::vector<float>(range_array, range_array + 1080);
        processed.intensities = scan_data->intensities;
        processed_publisher_->publish(processed);

        // Publish target marker
        auto marker = sensor_msgs::msg::LaserScan();
        marker.header = scan_data->header;
        marker.angle_min = scan_data->angle_min;
        marker.angle_max = scan_data->angle_max;
        marker.angle_increment = scan_data->angle_increment;
        marker.time_increment = scan_data->time_increment;
        marker.scan_time = scan_data->scan_time;
        marker.range_min = scan_data->range_min;
        marker.range_max = scan_data->range_max;
        marker.ranges = std::vector<float>(
            scan_data->ranges.size(),
            std::numeric_limits<float>::infinity()
        );
        marker.ranges[target_idx] = range_array[target_idx];
        marker.intensities = scan_data->intensities;
        marker_publisher_->publish(marker);

        // Publish drive command
        auto cmd = ackermann_msgs::msg::AckermannDriveStamped();
        cmd.drive.steering_angle = steering;
        cmd.drive.speed = 5.0;
        drive_publisher_->publish(cmd);
    }
}; 

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ReactiveFollowGap>());
    rclcpp::shutdown();
    return 0;
}