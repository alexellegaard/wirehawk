// ethercat_bridge_node.cpp — the ROS2 side of the bridge.
// Spawns the RT thread (soem_rt_loop), then bridges ROS2 topics <-> BridgeData.
// The RT thread never touches ROS2; this node never touches EtherCAT timing.

#include "wirehawk_ethercat_bridge/bridge.hpp"
#include "wirehawk_msgs/msg/motor_command.hpp"
#include "wirehawk_msgs/msg/motor_state.hpp"
#include "wirehawk_msgs/srv/jog_vel.hpp"
#include "wirehawk_msgs/srv/set_bridge_mode.hpp"
#include "std_msgs/msg/u_int32.hpp"

#include <rclcpp/rclcpp.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <thread>
#include <vector>

using wirehawk_bridge::BridgeData;
using wirehawk_bridge::Config;

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("ethercat_bridge");

    // ---- parameters (single source of truth: config yaml, no hardcoded values) ----
    Config cfg;
    node->declare_parameter("interface",     cfg.interface);
    node->declare_parameter("cycle_ns",      cfg.cycle_ns);
    node->declare_parameter("counts_per_rev", cfg.counts_per_rev);
    node->declare_parameter("num_motors",    cfg.num_motors);
    node->declare_parameter("rt_cpu",        cfg.rt_cpu);
    node->declare_parameter("max_speed",     cfg.max_speed);
    node->declare_parameter("max_accel",     cfg.max_accel);
    node->declare_parameter("pos_feedback_gain", cfg.pos_feedback_gain);
    node->declare_parameter("drive_pos_gain",     (int)cfg.drive_pos_gain);
    node->declare_parameter("drive_speed_gain",   (int)cfg.drive_speed_gain);
    node->declare_parameter("drive_speed_int_tc", (int)cfg.drive_speed_int_tc);
    node->declare_parameter("gear_ratio",    std::vector<double>{1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0});
    node->declare_parameter("mast_run",      cfg.mast_run);
    node->declare_parameter("spool_total_m", cfg.spool.total_m);
    node->declare_parameter("spool_core_d_m", cfg.spool.core_d_m);
    node->declare_parameter("spool_rope_d_m", cfg.spool.rope_d_m);
    node->declare_parameter("spool_turns_per_layer", cfg.spool.turns_per_layer);
    node->declare_parameter("spool_max_layers", cfg.spool.max_layers);
    node->declare_parameter("zero_ticks", std::vector<int64_t>{0, 0, 0, 0, 0, 0, 0, 0});
    node->declare_parameter("direction", std::vector<int64_t>{1, 1, 1, 1, 1, 1, 1, 1});
    node->declare_parameter("max_step", cfg.max_step);
    node->declare_parameter("max_following_error", cfg.max_following_error);
    node->declare_parameter("max_torque", cfg.max_torque);
    node->declare_parameter("pre_tension_torque", cfg.pre_tension_torque);
    node->declare_parameter("pre_tension_step", cfg.pre_tension_step);
    node->declare_parameter("impedance_stiffness", cfg.impedance_stiffness);
    node->declare_parameter("impedance_damping",  cfg.impedance_damping);
    node->declare_parameter("friction_coulomb",   cfg.friction_coulomb);
    node->declare_parameter("friction_viscous",   cfg.friction_viscous);
    node->declare_parameter("max_deflection",     cfg.max_deflection);

    cfg.interface      = node->get_parameter("interface").as_string();
    cfg.cycle_ns       = node->get_parameter("cycle_ns").as_int();
    cfg.counts_per_rev = node->get_parameter("counts_per_rev").as_int();
    cfg.num_motors     = node->get_parameter("num_motors").as_int();
    cfg.rt_cpu         = node->get_parameter("rt_cpu").as_int();
    cfg.max_speed      = node->get_parameter("max_speed").as_double();
    cfg.max_accel      = node->get_parameter("max_accel").as_double();
    cfg.pos_feedback_gain = node->get_parameter("pos_feedback_gain").as_double();
    cfg.drive_pos_gain     = (uint16_t)node->get_parameter("drive_pos_gain").as_int();
    cfg.drive_speed_gain   = (uint16_t)node->get_parameter("drive_speed_gain").as_int();
    cfg.drive_speed_int_tc = (uint16_t)node->get_parameter("drive_speed_int_tc").as_int();
    {
        auto g = node->get_parameter("gear_ratio").as_double_array();
        for (size_t i = 0; i < cfg.gear_ratio.size(); i++)
            cfg.gear_ratio[i] = (i < g.size()) ? g[i] : 1.0;
    }
    cfg.mast_run       = node->get_parameter("mast_run").as_double();
    cfg.spool.total_m  = node->get_parameter("spool_total_m").as_double();
    cfg.spool.core_d_m = node->get_parameter("spool_core_d_m").as_double();
    cfg.spool.rope_d_m = node->get_parameter("spool_rope_d_m").as_double();
    cfg.spool.turns_per_layer = node->get_parameter("spool_turns_per_layer").as_int();
    cfg.spool.max_layers = node->get_parameter("spool_max_layers").as_int();
    {
        auto z = node->get_parameter("zero_ticks").as_integer_array();
        for (size_t i = 0; i < cfg.zero_ticks.size(); i++)
            cfg.zero_ticks[i] = (i < z.size()) ? (int32_t)z[i] : 0;
    }
    {
        auto d = node->get_parameter("direction").as_integer_array();
        for (size_t i = 0; i < cfg.direction.size(); i++)
            cfg.direction[i] = (i < d.size() && d[i] < 0) ? -1 : 1;
    }
    cfg.max_step = node->get_parameter("max_step").as_int();
    cfg.max_following_error = node->get_parameter("max_following_error").as_int();
    cfg.max_torque = node->get_parameter("max_torque").as_int();
    cfg.pre_tension_torque = node->get_parameter("pre_tension_torque").as_int();
    cfg.pre_tension_step = node->get_parameter("pre_tension_step").as_int();
    cfg.impedance_stiffness = node->get_parameter("impedance_stiffness").as_double();
    cfg.impedance_damping   = node->get_parameter("impedance_damping").as_double();
    cfg.friction_coulomb    = node->get_parameter("friction_coulomb").as_double();
    cfg.friction_viscous    = node->get_parameter("friction_viscous").as_double();
    cfg.max_deflection      = node->get_parameter("max_deflection").as_int();

    BridgeData data;

    // ---- spawn the RT thread ----
    std::thread rt(wirehawk_bridge::soem_rt_loop, cfg, &data);

    // ---- publishers / subscribers ----
    auto state_pub = node->create_publisher<wirehawk_msgs::msg::MotorState>("state/motors", 10);

    // Schema-version heartbeat on a STABLE std_msgs type: readable even when the
    // MotorState schema is mismatched (the controller checks it and refuses to
    // command if it disagrees — see bridge.hpp::kSchemaVersion).
    auto schema_pub = node->create_publisher<std_msgs::msg::UInt32>("/wirehawk/schema_version", 10);
    auto schema_timer = node->create_wall_timer(std::chrono::seconds(1), [&]() {
        std_msgs::msg::UInt32 v;
        v.data = wirehawk_bridge::kSchemaVersion;
        schema_pub->publish(v);
    });

    auto cmd_sub = node->create_subscription<wirehawk_msgs::msg::MotorCommand>(
        "cmd/motors", 10,
        [&data, &cfg](wirehawk_msgs::msg::MotorCommand::SharedPtr msg) {
            // Feedforward velocity: d(position)/dt at the command rate, so the
            // RT interpolator can track the command's MOTION instead of deriving
            // it from the position gap (which caused a 100 Hz sawtooth).
            static auto last_t = std::chrono::steady_clock::now();
            static std::array<int32_t, wirehawk_bridge::MAX_MOTORS> last_pos{};
            static bool has_last = false;
            auto now = std::chrono::steady_clock::now();
            double dt = std::chrono::duration<double>(now - last_t).count();

            std::lock_guard<std::mutex> lk(data.mtx);
            int n = std::min<int>(msg->position.size(), cfg.num_motors);
            for (int i = 0; i < n; i++) {
                // free span [m] -> raw target (spool model + zero + mast_run)
                int32_t p = wirehawk_bridge::free_span_to_raw((double)msg->position[i], i, cfg);
                if (has_last && dt > 1e-6)
                    data.target_velocity[i] = (double)(p - last_pos[i]) / dt;
                last_pos[i] = p;
                data.target_position[i] = p;
                // per-cable gravity feed-forward (0.1% rated), added in the impedance law.
                // Empty/absent array = gravity compensation off (the GUI toggle sends zeros).
                data.gravity_torque[i] = (i < (int)msg->gravity_torque.size()) ? (double)msg->gravity_torque[i] : 0.0;
            }
            has_last = true;
            last_t = now;
            data.target_valid = true;
        });

    // ---- explicit bridge mode: 0 = POSITION (default), 1 = JOG ----
    auto mode_srv = node->create_service<wirehawk_msgs::srv::SetBridgeMode>(
        "/bridge/set_mode",
        [&data, &cfg, node](const std::shared_ptr<wirehawk_msgs::srv::SetBridgeMode::Request> req,
                            std::shared_ptr<wirehawk_msgs::srv::SetBridgeMode::Response> res) {
            if (req->mode == 0) {
                data.jog_active = false;
                RCLCPP_INFO(node->get_logger(), "set_mode(0): POSITION mode — following cmd/motors");
                res->success = true;
                res->message = "POSITION mode (follow cmd/motors)";
            } else if (req->mode == 1) {
                // Enter JOG mode: latch all motors at their current position (hold).
                std::lock_guard<std::mutex> lk(data.mtx);
                for (int i = 0; i < cfg.num_motors; i++)
                    data.jog_target[i] = data.actual_position[i];
                data.jog_active = true;
                RCLCPP_INFO(node->get_logger(), "set_mode(1): JOG mode — motors held at current position");
                res->success = true;
                res->message = "JOG mode (motors held; jog one at a time)";
            } else {
                RCLCPP_WARN(node->get_logger(), "set_mode(%d): invalid mode (0=POSITION, 1=JOG)", (int)req->mode);
                res->success = false;
                res->message = "invalid mode (0=POSITION, 1=JOG)";
            }
        });

    // ---- continuous jog velocity for ONE motor (only valid in JOG mode) ----
    auto jog_vel_srv = node->create_service<wirehawk_msgs::srv::JogVel>(
        "/bridge/jog_vel",
        [&data, &cfg, node](const std::shared_ptr<wirehawk_msgs::srv::JogVel::Request> req,
                            std::shared_ptr<wirehawk_msgs::srv::JogVel::Response> res) {
            if (!data.jog_active.load()) {
                RCLCPP_WARN(node->get_logger(), "jog_vel refused: not in JOG mode");
                res->success = false;
                res->message = "refused: not in JOG mode (call /bridge/set_mode mode=1 first)";
                return;
            }
            int motor = (int)req->motor - 1;  // 1-based (mast#) -> 0-based (slave idx)
            if (motor < 0 || motor >= cfg.num_motors) {
                RCLCPP_WARN(node->get_logger(), "jog_vel refused: motor %d out of range", (int)req->motor);
                res->success = false;
                res->message = "motor out of range (1.." + std::to_string(cfg.num_motors) + ")";
                return;
            }
            // m/s -> counts/s (core-layer spool circumference is a good enough
            // approximation for a jog), then clamp to max_speed.
            double circ = 3.14159265358979323846 * cfg.spool.core_d_m;
            double counts_per_m = (double)cfg.counts_per_rev * cfg.gear_ratio[motor] / circ;
            double vel = (double)req->velocity_mps * counts_per_m;
            if (vel > cfg.max_speed) vel = cfg.max_speed;
            if (vel < -cfg.max_speed) vel = -cfg.max_speed;
            {
                std::lock_guard<std::mutex> lk(data.mtx);
                data.jog_vel[motor] = vel;
            }
            RCLCPP_INFO(node->get_logger(), "jog_vel: motor %d %.4f m/s (%.0f counts/s)",
                        (int)req->motor, (double)req->velocity_mps, vel);
            res->success = true;
            res->message = "jog_vel set (motor " + std::to_string(req->motor) + ")";
        });

    // state publisher at ~100 Hz
    auto timer = node->create_wall_timer(std::chrono::milliseconds(10), [&]() {
        wirehawk_msgs::msg::MotorState msg;
        {
            std::lock_guard<std::mutex> lk(data.mtx);
            for (int i = 0; i < cfg.num_motors; i++) {
                // raw 0x6064 -> free span [m] (spool model + zero + mast_run)
                msg.position.push_back((float)wirehawk_bridge::raw_to_free_span(data.actual_position[i], i, cfg));
                msg.target.push_back((float)wirehawk_bridge::raw_to_free_span(data.commanded_target[i], i, cfg));
                msg.raw_position.push_back(data.actual_position[i]);
                msg.torque.push_back(data.actual_torque[i]);
                msg.status_word.push_back(data.status_word[i]);
                msg.error_code.push_back(data.error_code[i]);
            }
        }
        state_pub->publish(msg);
    });

    RCLCPP_INFO(node->get_logger(),
                "ethercat_bridge up: iface=%s, %d motor(s), %ld Hz RT loop on core %d",
                cfg.interface.c_str(), cfg.num_motors,
                (long)(1000000000L / cfg.cycle_ns), cfg.rt_cpu);

    rclcpp::spin(node);

    // ---- clean shutdown ----
    data.running = false;
    if (rt.joinable())
        rt.join();
    rclcpp::shutdown();
    return 0;
}
