#pragma once

#include "actuators.hpp"
#include "air_ctrl_node.hpp"
#include "auto_coordinator.hpp"
#include "c6x0.hpp"
#include "c6x0_motor_with_pid.hpp"
#include "can_encoder.hpp"
#include "exchange.hpp"
#include "host_comm.hpp"
#include "imu.hpp"
#include "memory_map.h"
#include "omni_chassis.hpp"
#include "pid_controller.hpp"
#include "remote_controller.hpp"
#include "robot_config.hpp"
#include "uart_port_dma.hpp"
#include "usart.h"
#include "vesc_motor.hpp"

/// @brief 与 TR2 共用的对象注册入口。总线先于挂载设备构造，所有对象具有静态存储期。
namespace robot {

inline constexpr auto& kDrive = r3::kRobot.drive;
inline constexpr auto& kReach = r3::kRobot.reach;
inline constexpr auto& kLaunch = r3::kRobot.launch;
inline constexpr auto& kAir = r3::kRobot.air;

inline CanBus can1_bus{hfdcan1};
inline CanBus can2_bus{hfdcan2};
inline CanBus can3_bus{hfdcan3};

DMA_BUFFER_BSS(uart3_debug_port)
inline UartPortDma<128, 128, 512> uart3_debug_port{huart3, {}};

DMA_BUFFER_BSS(uart6_port)
inline RemoteController::Port uart6_port{huart6, {}};
inline RemoteController remote_controller{uart6_port};

DMA_BUFFER_BSS(uart10_port)
inline Imu::Port uart10_port{huart10, {}};
inline Imu imu{uart10_port};

// CAN1  三台 M3508 共用 C620 电流帧 0x200，顺序与底盘解算及遥测一致
inline C6x0Bus can1_c6x0{can1_bus};
inline C6x0MotorWithPid<false> chassis_f_motor{can1_c6x0, C6x0Model::C620, "chassis_f", 1};
inline C6x0MotorWithPid<false> chassis_l_motor{can1_c6x0, C6x0Model::C620, "chassis_l", 2};
inline C6x0MotorWithPid<false> chassis_r_motor{can1_c6x0, C6x0Model::C620, "chassis_r", 3};
inline constexpr std::array wheels{&chassis_f_motor, &chassis_l_motor, &chassis_r_motor};

// CAN2  伸缩与拍球
inline C6x0Bus can2_c6x0{can2_bus};
inline C6x0Motor reach_motor{can2_c6x0, C6x0Model::C610, 1};
inline PidController reach_pid{"reach_speed"};

// CAN3  发射双电机与独立行程编码器
inline VescMotor launch_a_motor{can3_bus, 4, kLaunch.pole_pairs, kLaunch.reduction,
                                kLaunch.sign[0]};
inline VescMotor launch_b_motor{can3_bus, 5, kLaunch.pole_pairs, kLaunch.reduction,
                                kLaunch.sign[1]};
inline CanEncoder travel_encoder{can3_bus, 0x003};

// RS485-1  仅接管现场分配的输出位
DMA_BUFFER_BSS(rs4851_port)
inline Rs485Bus::Port rs4851_port{huart2, {}};
inline Rs485Bus rs4851_bus{rs4851_port};
inline AirCtrlNode air_ctrl_node{rs4851_bus, kAir.node, r3::kRobot.air_mask()};
using Channel = AirCtrlDriver::Channel;
inline AirCtrlDriver air_channels[]{
    {air_ctrl_node, Channel::CH1}, {air_ctrl_node, Channel::CH2}, {air_ctrl_node, Channel::CH3},
    {air_ctrl_node, Channel::CH4}, {air_ctrl_node, Channel::CH5},
};
static_assert(std::size(air_channels) == air_ctrl::kChannelCount);

// 应用对象和任务间快照
inline OmniChassis chassis{kDrive};
inline r3::BallHandler ball_handler;
inline r3::Launcher launcher;
inline host_comm::HostComm host_comm;
inline auto_mission::AutoCoordinator auto_coordinator{r3::kRobot, chassis, ball_handler, launcher};
inline r3::Actuators actuators{r3::kRobot};
inline Snapshot<air_ctrl::Feedback> air_feedback;
inline Snapshot<host_comm::DownToUpPacket> telemetry;

} // namespace robot
