#include "motor_base.hpp"
#include "motor_manager.hpp"

MotorBase::MotorBase() noexcept {
    MotorManager::register_motor(*this);
}
