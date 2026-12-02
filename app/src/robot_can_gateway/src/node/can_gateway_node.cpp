#include "robot_can_gateway/can_gateway_node.hpp"
#include "robot_can_gateway/can_protocol.hpp"
#include "robot_can_gateway/thread_tuning.hpp"

#include <chrono>
#include <cmath>

namespace robot_can_gateway
{

CanGatewayNode::CanGatewayNode(const std::string &can_iface)
	: Node("can_gateway")
	, odom_pose_{0.0, 0.0, 0.0}
	, last_odom_rx_ns_(0)
	, has_last_odom_rx_(false)
	, cached_accel_x_(0.0)
	, cached_accel_y_(0.0)
	, cached_accel_z_(0.0)
	, cached_mag_x_(0.0)
	, cached_mag_y_(0.0)
	, cached_mag_z_(0.0)
	, can_rx_transient_errors_(0)
	, safe_halt_(false)
	, running_(false)
{
	this->declare_parameter("can_interface", can_iface);

	std::string ifname = this->get_parameter("can_interface").as_string();

	if (!can_iface_.open(ifname)) {
		RCLCPP_ERROR(get_logger(), "Failed to open CAN interface '%s': %s",
			ifname.c_str(), can_iface_.get_last_error().c_str());
		// Don't shutdown — component may be loaded in a shared container.
		// Node stays alive but all telemetry processing will be no-ops.
		return;
	}

	RCLCPP_INFO(get_logger(), "Opened CAN interface '%s'", ifname.c_str());

	for (auto &c : frame_counts_) {
		c.store(0, std::memory_order_relaxed);
	}

	cached_vx_.store(0.0, std::memory_order_relaxed);
	cached_wz_.store(0.0, std::memory_order_relaxed);
	last_cmd_vel_ns_.store(0, std::memory_order_relaxed);
	last_heartbeat_ns_.store(0, std::memory_order_relaxed);
	last_can_rx_ns_.store(0, std::memory_order_relaxed);
	memset(prev_counts_, 0, sizeof(prev_counts_));

	// Publishers
	odom_raw_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom_raw",
		rclcpp::QoS(1).best_effort());
	imu_pub_  = this->create_publisher<sensor_msgs::msg::Imu>("/imu",
		rclcpp::QoS(1).best_effort());
	mag_pub_  = this->create_publisher<sensor_msgs::msg::MagneticField>("/mag",
		rclcpp::QoS(1).best_effort());
	diag_pub_ = this->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
		"/diagnostics", rclcpp::QoS(1).reliable());

	// Subscriptions
	cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
		"/cmd_vel", rclcpp::QoS(10).reliable(),
		std::bind(&CanGatewayNode::cmd_vel_callback, this, std::placeholders::_1));

	estop_sub_ = this->create_subscription<std_msgs::msg::Bool>(
		"/emergency_stop", rclcpp::QoS(1).reliable(),
		std::bind(&CanGatewayNode::estop_callback, this, std::placeholders::_1));

	// Timers
	process_timer_ = this->create_wall_timer(std::chrono::milliseconds(4),
		std::bind(&CanGatewayNode::process_telemetry, this));

	can_tx_timer_ = this->create_wall_timer(std::chrono::milliseconds(10),
		std::bind(&CanGatewayNode::can_tx_timer_callback, this));

	stats_timer_ = this->create_wall_timer(std::chrono::seconds(1),
		std::bind(&CanGatewayNode::publish_diagnostics, this));

}


CanGatewayNode::~CanGatewayNode()
{
	running_.store(false, std::memory_order_relaxed);
	if (can_thread_.joinable()) {
		can_thread_.join();
	}
	can_iface_.close();
}

void CanGatewayNode::enter_safe_halt(const char *reason)
{
	cached_vx_.store(0.0, std::memory_order_relaxed);
	cached_wz_.store(0.0, std::memory_order_relaxed);

	bool already_halted = safe_halt_.exchange(true, std::memory_order_acq_rel);
	if (already_halted) {
		return;
	}

	RCLCPP_ERROR(get_logger(),
		"Entering safe halt (%s): suppressing 0x101 drive commands", reason);

	if (can_iface_.is_open()) {
		struct can_frame halt_frame = {};
		halt_frame.can_id  = 0x102;
		halt_frame.len     = 1;
		halt_frame.data[0] = 0x01;
		if (!can_iface_.write(&halt_frame)) {
			RCLCPP_ERROR(get_logger(),
				"Failed to transmit 0x102 halt frame during safe halt: %s",
				can_iface_.get_last_error().c_str());
		}
	}
}

// ═══════════════════════════════════════════════════════════════
// CAN TX timer: 100Hz — send cached cmd_vel as 0x101
// ═══════════════════════════════════════════════════════════════

void CanGatewayNode::can_tx_timer_callback()
{
	if (safe_halt_.load(std::memory_order_acquire)) {
		return;
	}

	int64_t now_ns = this->now().nanoseconds();
	int64_t last_ns = last_cmd_vel_ns_.load(std::memory_order_relaxed);

	double v = cached_vx_.load(std::memory_order_relaxed);
	double w = cached_wz_.load(std::memory_order_relaxed);

	if (now_ns - last_ns > 200'000'000LL) {
		v = 0.0;
		w = 0.0;
	}

	WheelSpeeds ws = inverse_kinematics(v, w);
	protocol::MotorCommand cmd = {ws.m1, ws.m2, ws.m3, ws.m4};

	struct can_frame frame = {};
	frame.can_id = 0x101;
	frame.len    = protocol::encode_motor_command(frame.data, cmd);

	if (!can_iface_.write(&frame)) {
		RCLCPP_WARN_THROTTLE(get_logger(), *this->get_clock(), 5000,
			"CAN write error (0x101): %s", can_iface_.get_last_error().c_str());
	}
}

// ═══════════════════════════════════════════════════════════════
// Subscriptions
// ═══════════════════════════════════════════════════════════════

void CanGatewayNode::cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
	if (safe_halt_.load(std::memory_order_acquire)) {
		return;
	}
	cached_vx_.store(msg->linear.x,  std::memory_order_relaxed);
	cached_wz_.store(msg->angular.z, std::memory_order_relaxed);
	last_cmd_vel_ns_.store(this->now().nanoseconds(), std::memory_order_relaxed);
}

void CanGatewayNode::estop_callback(const std_msgs::msg::Bool::SharedPtr msg)
{
	struct can_frame frame = {};
	frame.can_id = 0x102;
	frame.len    = 1;
	frame.data[0] = msg->data ? 0x01 : 0x00;

	if (!can_iface_.write(&frame)) {
		RCLCPP_ERROR(get_logger(), "CAN write error (0x102): %s",
			can_iface_.get_last_error().c_str());
	}
}

// ═══════════════════════════════════════════════════════════════
// Loan API helpers — zero-copy publish (falls back to regular publish)
// ═══════════════════════════════════════════════════════════════

void CanGatewayNode::publish_odom_raw(const nav_msgs::msg::Odometry &msg)
{
	auto loaned = odom_raw_pub_->borrow_loaned_message();
	if (loaned.is_valid()) {
		loaned.get() = msg;
		odom_raw_pub_->publish(std::move(loaned));
	} else {
		odom_raw_pub_->publish(msg);
	}
}

void CanGatewayNode::publish_imu(const sensor_msgs::msg::Imu &msg)
{
	auto loaned = imu_pub_->borrow_loaned_message();
	if (loaned.is_valid()) {
		loaned.get() = msg;
		imu_pub_->publish(std::move(loaned));
	} else {
		imu_pub_->publish(msg);
	}
}

} // namespace robot_can_gateway

void robot_can_gateway::CanGatewayNode::start()
{
	running_.store(true, std::memory_order_relaxed);
	can_thread_ = std::thread(&robot_can_gateway::CanGatewayNode::can_read_loop, this);
}

int main(int argc, char **argv)
{
	rclcpp::init(argc, argv);

	auto node = std::make_shared<robot_can_gateway::CanGatewayNode>();
	if (!rclcpp::ok()) {
		rclcpp::shutdown();
		return 1;
	}

	node->start();

	// SCHED_FIFO 75 — executor thread (timers + callbacks + publish)
	if (robot_can_gateway::pin_realtime(75) != 0) {
		RCLCPP_WARN(rclcpp::get_logger("can_gateway"),
			"Failed to set SCHED_FIFO 75 for executor thread: %s", strerror(errno));
	}

	rclcpp::spin(node);
	rclcpp::shutdown();
	return 0;
}
