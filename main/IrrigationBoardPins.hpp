#pragma once

#include <stdint.h>

// Provisional ESP32-S3 pin map transcribed from the previous firmware's
// product/VIIS_8OUT_4IN/feature.ini. Verify against the board before enabling
// real valves or the pump. Inputs retain the old firmware's active levels.
namespace IrrigationBoardPins {

constexpr uint8_t INPUT_COUNT = 8;
constexpr int8_t INPUTS[INPUT_COUNT] = {1, 2, 3, 4, 5, 6, 15, 16};

constexpr uint8_t OUTPUT_COUNT = 8;
constexpr int8_t OUTPUTS[OUTPUT_COUNT] = {20, 19, 21, 42, 41, 40, 39, 38};

constexpr uint8_t VALVE_COUNT = 6;
constexpr uint8_t PUMP_OUTPUT = 6;
constexpr uint8_t ALARM_OUTPUT = 7;

constexpr int8_t CONFIG_BUTTON = 0;
constexpr int8_t STATUS_LED = 45;
constexpr int8_t RS485_TX = 17;
constexpr int8_t RS485_RX = 18;
// Use -1 for an auto-direction transceiver, or set the verified DE/RE pin.
constexpr int8_t RS485_DE_RE = -1;

// ADS1115 pressure converter is connected over I2C; sensor signal goes to A0.
constexpr int8_t PRESSURE_I2C_SDA_GPIO = 8;
constexpr int8_t PRESSURE_I2C_SCL_GPIO = 9;

}  // namespace IrrigationBoardPins
