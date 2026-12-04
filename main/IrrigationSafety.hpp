#pragma once

#include <stdint.h>

#include "IrrigationBoardIo.hpp"

class IrrigationSafety {
public:
    enum class State : uint16_t { Idle, ValvePrestart, Pumping, StopDelay };
    enum class Fault : uint16_t { None, Io, PumpRuntimeLimit };

    explicit IrrigationSafety(IrrigationBoardIo &io) : _io(io) {}

    bool begin();
    bool requestValves(uint16_t mask);
    void stop(uint32_t nowMs);
    bool resetFault();
    void loop(uint32_t nowMs);

    uint16_t requestedValves() const { return _requested; }
    State state() const { return _state; }
    Fault fault() const { return _fault; }
    bool ready() const { return _ready; }

private:
    bool applyValves(uint16_t mask);
    void trip(Fault fault, uint32_t nowMs);
    void stopPump(uint32_t nowMs);

    IrrigationBoardIo &_io;
    State _state = State::Idle;
    Fault _fault = Fault::None;
    uint16_t _requested = 0;
    uint16_t _applied = 0;
    uint32_t _stateStartedMs = 0;
    bool _ready = false;
};
