#include "robot_io.hpp"

#include "limit_inputs.hpp"
#include "robot.hpp"

#include <array>

namespace robot {
namespace {
r3::Remote remote_input() {
    const auto rc = remote_controller.get_latest_data();
    if (!rc) return {};

    constexpr float kSwitch = 0.5f;
    r3::Remote input{
        .online = true,
        .automatic = rc->se_button > kSwitch,
        .pause = rc->sa_button > kSwitch,
        .permit = rc->sd_button > kSwitch,
        .stick = {rc->right_stick_y, -rc->right_stick_x, -rc->left_stick_x},
    };
    input.read_switches(rc->sb_switch, rc->sc_switch, r3::kRobot.air_checkout);
    return input;
}

void sample_mechanics(r3::Inputs& in) {
    constexpr std::array kWheelFlags{r3::Front, r3::Left, r3::Right};
    static_assert(kWheelFlags.size() == wheels.size());

    // 同步采集 CAN 反馈和光电门计数。中断优先级须在 FreeRTOS 可屏蔽范围内。
    const rtos::CriticalSection guard;
    in.now = rtos::now_ms();
    auto& fb = in.sensors;
    fb.tx_failed = !actuators.tx_ok();
    fb.limits = read_limits();
    for (std::size_t i = 0; i < wheels.size(); ++i) {
        fb.wheels[i] = kDrive.wheel_rpm(i, wheels[i]->get_current_speed());
        if (wheels[i]->is_online()) fb.online |= kWheelFlags[i];
    }
    fb.launch = {launch_a_motor.rpm(), launch_b_motor.rpm()};
    fb.launch_ms = {launch_a_motor.get_last_feedback_ms(), launch_b_motor.get_last_feedback_ms()};
    fb.travel_m = travel_encoder.sensor().travel_m;
    fb.reach_rad = kReach.sign * reach_motor.get_current_sum_pos();
    fb.reach_motor_rad_s = reach_motor.get_current_speed();
    if (reach_motor.is_online() && reach_motor.get_error_code() == 0) fb.online |= r3::Reach;
    if (launch_a_motor.is_online()) fb.online |= r3::LaunchA;
    if (launch_b_motor.is_online()) fb.online |= r3::LaunchB;
    if (travel_encoder.sensor().online(in.now)) fb.online |= r3::Encoder;
}

} // namespace

r3::Inputs sample() {
    r3::Inputs in{};
    in.host = host_comm.latest_command();
    in.rc = remote_input();
    in.sensors.air = air_feedback.read();
    if (const auto data = imu.get_latest_data()) {
        in.sensors.yaw = data->yaw_rad;
        in.sensors.gyro = data->gyro_z;
        in.sensors.online |= r3::ImuOk;
    }
    sample_mechanics(in);
    return in;
}

void publish(const r3::Inputs& in, const r3::Outputs& out) {
    {
        const rtos::CriticalSection guard;
        actuators.publish(in, out);
    }
    telemetry.publish(auto_coordinator.telemetry(in, out));
}

} // namespace robot
