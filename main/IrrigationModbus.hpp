#pragma once

#include <stdint.h>

namespace IrrigationModbus {

enum class Exception : uint8_t {
    None = 0,
    IllegalFunction = 1,
    IllegalAddress = 2,
    IllegalValue = 3,
    SlaveFailure = 4,
    SlaveBusy = 6,
};

struct Registers {
    uint16_t (*readOutputs)();
    uint16_t (*readInputs)();
    uint16_t (*readPressure)();
    Exception (*write)(uint16_t address, uint16_t value);
    Exception (*writeCoils)(uint16_t selection, uint16_t values);
};

bool begin();
void poll(const Registers &registers);

}  // namespace IrrigationModbus
