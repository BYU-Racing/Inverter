#include "app_bridge.h"
#include "motor_control.hpp"

extern "C" void app_adcTask() {}

extern "C" void app_canTask() {}

extern "C" void app_motorCalcTask() { calculate_changes(); }