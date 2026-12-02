// telemetry.cpp -- the two telemetry threads' bodies.
//
// Split out of can_gateway_node.cpp, which was 490 lines and told three
// stories: how the node is assembled, what it does with incoming frames, and
// what it reports once a second. This file is the middle one.
//
// can_read_loop() runs on its own thread pinned SCHED_FIFO 80 and does one
// thing: read a frame, push it, never decode.
// process_telemetry() is the 250 Hz timer callback that drains the ring in
// batches of 64 and turns frames into /odom_raw, /imu and /mag.
//
// Both are CanGatewayNode members, so nothing here is new API: the class
// declaration in can_gateway_node.hpp is unchanged.

#include "robot_can_gateway/can_gateway_node.hpp"
#include "robot_can_gateway/can_protocol.hpp"
#include "robot_can_gateway/thread_tuning.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>

namespace robot_can_gateway
{

static bool is_transient_read_errno(int err)
{
	return err == ENOBUFS || err == EINTR || err == EAGAIN || err == EWOULDBLOCK;
}

// ═══════════════════════════════════════════════════════════════
// Thread 1: CAN read — only push to ring buffer
// ═══════════════════════════════════════════════════════════════

void CanGatewayNode::can_read_loop()
{
	// SCHED_FIFO 80 — highest priority for CAN I/O thread
	if (pin_realtime(80) != 0) {
		RCLCPP_WARN(get_logger(),
			"Failed to set SCHED_FIFO 80 for CAN read thread: %s "
			"(try: sudo setcap cap_sys_nice=ep <binary>)", strerror(errno));
	}

	struct can_frame frame;

	while (running_.load(std::memory_order_relaxed)) {
		int read_err = 0;
		if (!can_iface_.read(&frame, &read_err)) {
			if (!running_.load(std::memory_order_relaxed)) {
				break;
			}
			if (is_transient_read_errno(read_err)) {
				uint64_t n_err = can_rx_transient_errors_.fetch_add(1, std::memory_order_relaxed) + 1;
				RCLCPP_WARN_THROTTLE(get_logger(), *this->get_clock(), 1000,
					"Transient CAN read error (%s, total=%lu); continuing",
					can_iface_.get_last_error().c_str(),
					static_cast<unsigned long>(n_err));
				continue;
			}

			RCLCPP_ERROR(get_logger(), "Fatal CAN read error (errno=%d): %s",
				read_err, can_iface_.get_last_error().c_str());
			enter_safe_halt("fatal CAN read error");
			break;
		}

		int64_t rx_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
			std::chrono::steady_clock::now().time_since_epoch()).count();
		if (!rx_ring_.push(frame, rx_ns)) {
			// Ring buffer full — frame dropped
			frame_counts_[6].fetch_add(1, std::memory_order_relaxed);	// overflow count
		}
	}

	RCLCPP_INFO(get_logger(), "CAN read thread exiting");
}

// ═══════════════════════════════════════════════════════════════
// Thread 2: 250Hz timer — drain ring buffer, decode, publish
// ═══════════════════════════════════════════════════════════════

void CanGatewayNode::process_telemetry()
{
	StampedCanFrame frames[64];
	size_t n = rx_ring_.pop_all(frames, 64);

	for (size_t i = 0; i < n; i++) {
		const auto &f = frames[i].frame;
		int64_t rx_steady_ns = frames[i].stamp_ns;
		uint32_t id = f.can_id & CAN_SFF_MASK;
		frame_counts_[7].fetch_add(1, std::memory_order_relaxed);
		last_can_rx_ns_.store(this->now().nanoseconds(), std::memory_order_relaxed);

		switch (id) {

		// ── 0x201: 4-wheel speeds → /odom_raw (125Hz, one frame = all 4 wheels) ─
		case 0x201: {
			frame_counts_[0].fetch_add(1, std::memory_order_relaxed);
			auto s = protocol::decode_motor_speeds(f);
			WheelSpeeds ws = {s.m1, s.m2, s.m3, s.m4};
			VehicleTwist vt = forward_kinematics(ws);
			double dt = ODOMETRY_DT;
			if (has_last_odom_rx_ && rx_steady_ns > last_odom_rx_ns_) {
				dt = static_cast<double>(rx_steady_ns - last_odom_rx_ns_) * 1e-9;
				dt = std::clamp(dt, 1e-6, 0.05);
			} else if (has_last_odom_rx_) {
				dt = 1e-6;
			}
			last_odom_rx_ns_ = rx_steady_ns;
			has_last_odom_rx_ = true;
			odometry_integrate(odom_pose_, vt, dt);

			auto msg = nav_msgs::msg::Odometry();
			msg.header.stamp    = this->now();
			msg.header.frame_id = "odom";
			msg.child_frame_id  = "base_footprint";
			msg.pose.pose.position.x = odom_pose_.x;
			msg.pose.pose.position.y = odom_pose_.y;
			double half_θ = odom_pose_.θ * 0.5;
			msg.pose.pose.orientation.z = std::sin(half_θ);
			msg.pose.pose.orientation.w = std::cos(half_θ);
			msg.twist.twist.linear.x  = vt.v_x;
			msg.twist.twist.angular.z = vt.w_z;
			msg.pose.covariance[0]  = -1.0;
			msg.pose.covariance[7]  = -1.0;
			msg.pose.covariance[35] = -1.0;
			msg.twist.covariance[0] = 0.0226;	// calibrated 0.3m/s straight
			msg.twist.covariance[35]= 0.0613;	// calibrated 0.5rad/s rotation
			publish_odom_raw(msg);

			// TF odom→base_footprint now published by EKF (robot_localization)
			break;
		}

		// ── 0x202: 4-wheel PWM — count only (diagnostics) ─
		case 0x202:
			frame_counts_[1].fetch_add(1, std::memory_order_relaxed);
			break;

		// ── 0x203: cache accel ────────────────────────────
		case 0x203: {
			frame_counts_[2].fetch_add(1, std::memory_order_relaxed);
			auto raw = protocol::decode_imu_accel(f);
			auto si  = protocol::raw_to_si(raw);
			cached_accel_x_ = si.ax;
			cached_accel_y_ = si.ay;
			cached_accel_z_ = si.az;
			break;
		}

		// ── 0x204: gyro + cached accel → /imu ─────────────
		case 0x204: {
			frame_counts_[3].fetch_add(1, std::memory_order_relaxed);
			auto raw = protocol::decode_imu_gyro(f);
			auto si  = protocol::raw_to_si(raw);

			auto msg = sensor_msgs::msg::Imu();
			msg.header.stamp    = this->now();
			msg.header.frame_id = "imu_link";
			msg.linear_acceleration.x = cached_accel_x_;
			msg.linear_acceleration.y = cached_accel_y_;
			msg.linear_acceleration.z = cached_accel_z_;
			msg.angular_velocity.x = si.gx * M_PI / 180.0;
			msg.angular_velocity.y = si.gy * M_PI / 180.0;
			msg.angular_velocity.z = si.gz * M_PI / 180.0;
			msg.linear_acceleration_covariance[0] = -1.0;
			msg.angular_velocity_covariance[0]    = -1.0;
			msg.orientation_covariance[0]          = -1.0;
			publish_imu(msg);
			break;
		}

		// ── 0x205: mag+temp → /mag (20Hz) ────────────────
		case 0x205: {
			frame_counts_[4].fetch_add(1, std::memory_order_relaxed);
			auto raw = protocol::decode_imu_mag_temp(f);
			auto si  = protocol::raw_to_si(raw);
			cached_mag_x_ = si.mx;
			cached_mag_y_ = si.my;
			cached_mag_z_ = si.mz;

			auto msg = sensor_msgs::msg::MagneticField();
			msg.header.stamp    = this->now();
			msg.header.frame_id = "imu_link";
			msg.magnetic_field.x = si.mx * 1e-6;	// µT → T
			msg.magnetic_field.y = si.my * 1e-6;
			msg.magnetic_field.z = si.mz * 1e-6;
			msg.magnetic_field_covariance[0] = -1.0;
			mag_pub_->publish(msg);
			break;
		}

		// ── 0x206: system status — count + heartbeat ──────
		case 0x206: {
			frame_counts_[5].fetch_add(1, std::memory_order_relaxed);
			last_heartbeat_ns_.store(this->now().nanoseconds(), std::memory_order_relaxed);
			// Log status flags on change
			static uint8_t last_flags = 0xFF;
			auto st = protocol::decode_sys_status(f);
			if (st.flags != last_flags) {
				last_flags = st.flags;
				RCLCPP_INFO(get_logger(), "System status: flags=0x%02X fault=0x%02X",
					st.flags, st.fault_code);
			}
			break;
		}

		// ── 0x101: motor command echo (loopback disabled, STM32 may echo) ─
		case 0x101:
			// counted separately — not telemetry, counted in frame_counts_[6] below
			break;

		default:
			break;
		}
	}
}

} // namespace robot_can_gateway
