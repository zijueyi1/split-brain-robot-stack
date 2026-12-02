// diagnostics.cpp -- the 1 Hz /diagnostics report.
//
// Split out of can_gateway_node.cpp. This is the only part of the node that
// turns counters into a user-facing judgement ("heartbeat lost", "bus silent",
// "frames dropped"), which is a different job from moving frames.
//
// Rates are per second, computed from the delta against prev_counts_, so the
// first report after start-up is measured against zeros and reads high - that
// is intended: it shows the ring filling rather than hiding it.

#include "robot_can_gateway/can_gateway_node.hpp"

namespace robot_can_gateway
{

// ═══════════════════════════════════════════════════════════════
// Diagnostics (1Hz)
// ═══════════════════════════════════════════════════════════════

void CanGatewayNode::publish_diagnostics()
{
	auto total = frame_counts_[7].load(std::memory_order_relaxed);
	auto drop  = frame_counts_[6].load(std::memory_order_relaxed);
	auto rx_transient_errors = can_rx_transient_errors_.load(std::memory_order_relaxed);
	bool safe_halt = safe_halt_.load(std::memory_order_acquire);

	// Per-second rates
	uint64_t rates[8];
	for (int i = 0; i < 8; i++) {
		uint64_t cur = (i == 7) ? total : ((i == 6) ? drop :
			frame_counts_[i].load(std::memory_order_relaxed));
		rates[i] = cur - prev_counts_[i];
		prev_counts_[i] = cur;
	}

	int64_t now_ns = this->now().nanoseconds();
	int64_t hb_ns  = last_heartbeat_ns_.load(std::memory_order_relaxed);
	int64_t rx_ns  = last_can_rx_ns_.load(std::memory_order_relaxed);
	double hb_age  = (hb_ns > 0) ? (now_ns - hb_ns) / 1e9 : -1.0;
	double rx_age  = (rx_ns > 0) ? (now_ns - rx_ns) / 1e9 : -1.0;

	diagnostic_msgs::msg::DiagnosticArray diag;
	diag.header.stamp = this->now();

	auto make_status = [&](const char *name, int idx, double expected_hz,
	                        double lo_hz, const char *desc) {
		diagnostic_msgs::msg::DiagnosticStatus s;
		s.name = name;
		bool ok = (rates[idx] >= lo_hz);
		s.level = ok ? diagnostic_msgs::msg::DiagnosticStatus::OK
		             : diagnostic_msgs::msg::DiagnosticStatus::WARN;
		s.message = ok
			? std::string(desc) + ": " + std::to_string(rates[idx]) + " Hz (OK)"
			: std::string(desc) + ": " + std::to_string(rates[idx])
				+ " Hz (expected ~" + std::to_string((int)expected_hz) + " Hz)";
		return s;
	};

	// ── Telemetry frame rates ──────────────────────────────
	diag.status.push_back(make_status("CAN 0x201 Speeds", 0, 125, 50, "Motor speeds"));
	diag.status.push_back(make_status("CAN 0x202 PWM",    1,  10,  2, "Motor PWM"));
	diag.status.push_back(make_status("CAN 0x203 Accel",  2, 250, 50, "Accelerometer"));
	diag.status.push_back(make_status("CAN 0x204 Gyro",   3, 250, 50, "Gyroscope"));
	diag.status.push_back(make_status("CAN 0x205 Mag",    4,  20,  5, "Magnetometer"));

	// ── STM32 heartbeat (0x206 @ 1Hz) ─────────────────────
	{
		diagnostic_msgs::msg::DiagnosticStatus s;
		s.name = "STM32 Heartbeat";
		s.values.push_back(
			diagnostic_msgs::msg::KeyValue()
			.set__key("0x206_rate").set__value(std::to_string(rates[5]) + " Hz"));
		s.values.push_back(
			diagnostic_msgs::msg::KeyValue()
			.set__key("last_0x206_age").set__value(std::to_string(hb_age) + " s"));

		if (hb_age < 0) {
			s.level = diagnostic_msgs::msg::DiagnosticStatus::STALE;
			s.message = "No heartbeat received yet";
		} else if (hb_age > 5.0) {
			s.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
			s.message = "STM32 heartbeat lost (>5s)";
		} else if (hb_age > 2.0) {
			s.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
			s.message = "STM32 heartbeat late (>2s)";
		} else {
			s.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
			s.message = "Heartbeat OK (" + std::to_string((int)(hb_age * 1000)) + "ms ago)";
		}
		diag.status.push_back(s);
	}

	// ── Ring buffer ───────────────────────────────────────
	{
		diagnostic_msgs::msg::DiagnosticStatus s;
		s.name = "Ring Buffer";
		s.values.push_back(
			diagnostic_msgs::msg::KeyValue()
			.set__key("drops_per_sec").set__value(std::to_string(rates[6])));
		if (rates[6] > 0) {
			s.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
			s.message = std::to_string(rates[6]) + " frames dropped this second";
		} else {
			s.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
			s.message = "No drops";
		}
		diag.status.push_back(s);
	}

	// ── CAN bus liveness ──────────────────────────────────
	{
		diagnostic_msgs::msg::DiagnosticStatus s;
		s.name = "CAN Bus";
		s.values.push_back(
			diagnostic_msgs::msg::KeyValue()
			.set__key("total_fps").set__value(std::to_string(rates[7]) + " Hz"));
		s.values.push_back(
			diagnostic_msgs::msg::KeyValue()
			.set__key("last_rx_age").set__value(std::to_string(rx_age) + " s"));
		s.values.push_back(
			diagnostic_msgs::msg::KeyValue()
			.set__key("rx_transient_errors").set__value(std::to_string(rx_transient_errors)));
		s.values.push_back(
			diagnostic_msgs::msg::KeyValue()
			.set__key("safe_halt").set__value(safe_halt ? "true" : "false"));

		if (safe_halt) {
			s.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
			s.message = "Safe halt active — CAN read loop exited on fatal error";
		} else if (rx_age < 0) {
			s.level = diagnostic_msgs::msg::DiagnosticStatus::STALE;
			s.message = "No CAN data received yet";
		} else if (rx_age > 1.0) {
			s.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
			s.message = "CAN bus silent (>1s) — check wiring/STM32";
		} else if (rx_age > 0.5) {
			s.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
			s.message = "CAN bus gaps detected";
		} else if (rates[7] < 300) {
			s.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
			s.message = "Total fps low: " + std::to_string(rates[7]) + " (expected ~700)";
		} else {
			s.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
			s.message = "CAN bus active (" + std::to_string(rates[7]) + " fps)";
		}
		diag.status.push_back(s);
	}

	diag_pub_->publish(diag);

	// Also keep the log line for quick terminal view
	RCLCPP_INFO(get_logger(),
		"diag: Speeds=%luHz PWM=%luHz Accel=%luHz Gyro=%luHz Mag=%luHz "
		"HBeat=%luHz total=%luHz drops=%lu rx_err=%lu safe_halt=%d hb_age=%.1fs",
		rates[0], rates[1], rates[2], rates[3], rates[4],
		rates[5], rates[7], rates[6],
		static_cast<unsigned long>(rx_transient_errors),
		safe_halt ? 1 : 0, hb_age);
}

} // namespace robot_can_gateway
