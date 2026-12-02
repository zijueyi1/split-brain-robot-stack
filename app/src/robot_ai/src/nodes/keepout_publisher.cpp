// obstacle_publisher.cpp — subscribe /detections + depth → publish PointCloud2 for Nav2 costmap
// Each detection's bbox center is projected to 3D using real depth from Astra Pro.
#include <atomic>
#include <memory>
#include <string>
#include <cmath>
#include <limits>
#include <algorithm>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>

#include "robot_ai/keepout_projection.hpp"

class ObstaclePublisher : public rclcpp::Node {
public:
	explicit ObstaclePublisher(const rclcpp::NodeOptions& opts = rclcpp::NodeOptions())
		: rclcpp::Node("obstacle_publisher", opts)
	{
		depth_topic_ = declare_parameter("depth_topic", "/depth/image_raw");
		color_info_topic_ = declare_parameter("color_info_topic", "/camera/color/camera_info");
		color_width_.store(static_cast<int>(declare_parameter<int>("color_width", 640)),
			std::memory_order_relaxed);
		color_height_.store(static_cast<int>(declare_parameter<int>("color_height", 480)),
			std::memory_order_relaxed);
		depth_baseline_offset_px_ = static_cast<int>(
			declare_parameter<int>("depth_baseline_offset_px", 12));
		fx_.store(static_cast<float>(declare_parameter<double>("fx", 570.34)),
			std::memory_order_relaxed);
		fy_.store(static_cast<float>(declare_parameter<double>("fy", 570.34)),
			std::memory_order_relaxed);
		cx_opt_.store(static_cast<float>(declare_parameter<double>("cx", -1.0)),
			std::memory_order_relaxed);
		cy_opt_.store(static_cast<float>(declare_parameter<double>("cy", -1.0)),
			std::memory_order_relaxed);

		if (color_width_.load(std::memory_order_relaxed) <= 0 ||
		    color_height_.load(std::memory_order_relaxed) <= 0) {
			RCLCPP_WARN(get_logger(),
				"Invalid initial color dimensions (%dx%d); waiting for valid CameraInfo",
				color_width_.load(std::memory_order_relaxed),
				color_height_.load(std::memory_order_relaxed));
		}

		sub_dets_ = create_subscription<vision_msgs::msg::Detection2DArray>(
			"/detections", rclcpp::SensorDataQoS(),
			std::bind(&ObstaclePublisher::on_detections, this, std::placeholders::_1));
		sub_depth_ = create_subscription<sensor_msgs::msg::Image>(
			depth_topic_, rclcpp::SensorDataQoS(),
			std::bind(&ObstaclePublisher::on_depth, this, std::placeholders::_1));
		sub_color_info_ = create_subscription<sensor_msgs::msg::CameraInfo>(
			color_info_topic_, rclcpp::SensorDataQoS(),
			std::bind(&ObstaclePublisher::on_color_info, this, std::placeholders::_1));
		pub_cloud_ = create_publisher<sensor_msgs::msg::PointCloud2>("/detection_obstacles", 10);
		RCLCPP_INFO(get_logger(),
			"Ready — depth from %s (color=%dx%d, offset=%dpx) → /detection_obstacles",
			depth_topic_.c_str(),
			color_width_.load(std::memory_order_relaxed),
			color_height_.load(std::memory_order_relaxed),
			depth_baseline_offset_px_);
	}

private:
	static constexpr float kFallbackDist = 1.0f;  // fallback if depth pixel invalid

	void on_color_info(const sensor_msgs::msg::CameraInfo::ConstSharedPtr& msg) {
		if (msg->width > 0 && msg->height > 0) {
			color_width_.store(static_cast<int>(msg->width), std::memory_order_relaxed);
			color_height_.store(static_cast<int>(msg->height), std::memory_order_relaxed);
		}
		if (msg->k[0] > 0.0 && msg->k[4] > 0.0) {
			fx_.store(static_cast<float>(msg->k[0]), std::memory_order_relaxed);
			fy_.store(static_cast<float>(msg->k[4]), std::memory_order_relaxed);
			cx_opt_.store(static_cast<float>(msg->k[2]), std::memory_order_relaxed);
			cy_opt_.store(static_cast<float>(msg->k[5]), std::memory_order_relaxed);
		}
	}

	void on_depth(const sensor_msgs::msg::Image::ConstSharedPtr& msg) {
		if (!depth_checked_) {
			RCLCPP_INFO(get_logger(), "Depth: %dx%d, encoding=%s, step=%d",
				msg->width, msg->height, msg->encoding.c_str(), msg->step);
			depth_checked_ = true;
		}
		last_depth_ = msg;
	}

	void on_detections(const vision_msgs::msg::Detection2DArray::ConstSharedPtr& msg) {
		if (msg->detections.empty()) return;

		auto depth = last_depth_;  // snapshot to avoid race
		int dw = 0, dh = 0;
		const uint16_t* ddata = nullptr;
		if (depth && depth->width > 0 && depth->height > 0) {
			bool ok = (depth->encoding == "16UC1" || depth->encoding == "mono16");
			if (!ok && !depth_checked_) {
				RCLCPP_WARN(get_logger(), "Depth encoding '%s' not 16UC1/mono16 — fallback to 1.0m",
					depth->encoding.c_str());
				depth_checked_ = true;
			}
			const size_t expected_bytes =
				static_cast<size_t>(depth->width) * static_cast<size_t>(depth->height) * sizeof(uint16_t);
			if (ok && depth->data.size() >= expected_bytes) {
				dw = static_cast<int>(depth->width);
				dh = static_cast<int>(depth->height);
				ddata = reinterpret_cast<const uint16_t*>(depth->data.data());
			}
		}

		const int color_w = color_width_.load(std::memory_order_relaxed);
		const int color_h = color_height_.load(std::memory_order_relaxed);
		const float fx_val = fx_.load(std::memory_order_relaxed);
		const float fy_val = fy_.load(std::memory_order_relaxed);
		const float cx_val = cx_opt_.load(std::memory_order_relaxed);
		const float cy_val = cy_opt_.load(std::memory_order_relaxed);

		sensor_msgs::msg::PointCloud2 cloud;
		cloud.header = msg->header;
		cloud.header.frame_id = "camera_color_optical_frame";
		cloud.height = 1;
		cloud.width = static_cast<uint32_t>(msg->detections.size());
		cloud.is_dense = false;

		sensor_msgs::PointCloud2Modifier mod(cloud);
		mod.setPointCloud2Fields(3,
			"x", 1, sensor_msgs::msg::PointField::FLOAT32,
			"y", 1, sensor_msgs::msg::PointField::FLOAT32,
			"z", 1, sensor_msgs::msg::PointField::FLOAT32);
		mod.resize(cloud.width);

		sensor_msgs::PointCloud2Iterator<float> ix(cloud, "x");
		sensor_msgs::PointCloud2Iterator<float> iy(cloud, "y");
		sensor_msgs::PointCloud2Iterator<float> iz(cloud, "z");

		for (const auto& det : msg->detections) {
			if (det.results.empty()) {
				*ix = *iy = *iz = std::numeric_limits<float>::quiet_NaN();
				++ix; ++iy; ++iz;
				continue;
			}

			float cx = det.bbox.center.position.x;  // color pixel x
			float cy = det.bbox.center.position.y;  // color pixel y
			if (!std::isfinite(cx) || !std::isfinite(cy)) {
				*ix = *iy = *iz = std::numeric_limits<float>::quiet_NaN();
				++ix; ++iy; ++iz;
				continue;
			}

			// Project color center into depth coordinates, then apply depth-space baseline offset
			const size_t depth_elems = ddata ? (depth->data.size() / sizeof(uint16_t)) : 0u;
			const float dist = robot_ai::sample_depth_window_m(
				ddata, depth_elems, dw, dh, cx, cy, color_w, color_h,
				depth_baseline_offset_px_, kFallbackDist);

			// Pinhole projection using CameraInfo intrinsics (fallback to parameterized resolution center)
			const robot_ai::Point3D pt = robot_ai::backproject_color_pixel(
				cx, cy, dist, color_w, color_h, fx_val, fy_val, cx_val, cy_val);
			*ix = pt.x;
			*iy = pt.y;
			*iz = pt.z;
			++ix; ++iy; ++iz;
		}

		pub_cloud_->publish(cloud);
	}

	rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr sub_dets_;
	rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_depth_;
	rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_color_info_;
	rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_cloud_;
	sensor_msgs::msg::Image::ConstSharedPtr last_depth_;
	std::string depth_topic_;
	std::string color_info_topic_;
	std::atomic<int> color_width_{640};
	std::atomic<int> color_height_{480};
	int depth_baseline_offset_px_ = 12;
	std::atomic<float> fx_{570.34f};
	std::atomic<float> fy_{570.34f};
	std::atomic<float> cx_opt_{-1.0f};
	std::atomic<float> cy_opt_{-1.0f};
	bool depth_checked_ = false;
};

int main(int argc, char** argv) {
	rclcpp::init(argc, argv);
	rclcpp::spin(std::make_shared<ObstaclePublisher>());
	rclcpp::shutdown();
	return 0;
}
