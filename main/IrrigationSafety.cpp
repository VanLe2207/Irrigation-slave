#include "IrrigationSafety.hpp"

#include "IrrigationBoardPins.hpp"
#include "esp_log.h"

namespace {
constexpr uint32_t kValvePrestartMs = 5000;
constexpr uint32_t kValveStopDelayMs = 5000;
constexpr uint32_t kPumpMaxRuntimeMs = 3600000;
constexpr char kTag[] = "irrigation_safety";
}

bool IrrigationSafety::begin()
{
    _ready = _io.begin();
    if (!_ready) _fault = Fault::Io;
    return _ready;
}

bool IrrigationSafety::requestValves(uint16_t mask)
{
    if (mask == 0) {
        _requested = 0;
        return true;
    }
    if (!_ready || _fault != Fault::None
        || (_state == State::StopDelay && mask != _requested)
        || (mask >> IrrigationBoardPins::VALVE_COUNT) != 0) {
        return false;
    }
    _requested = mask;
    return true;
}

bool IrrigationSafety::applyValves(uint16_t mask)
{
    bool ok = true;
    for (uint8_t i = 0; i < IrrigationBoardPins::VALVE_COUNT; ++i) {
        const bool on = (mask & (1U << i)) != 0;
        if (_io.outputState(i) != on) ok = _io.setValve(i, on) && ok;
    }
    if (ok) _applied = mask;
    return ok;
}

void IrrigationSafety::stopPump(uint32_t nowMs)
{
    _state = State::StopDelay;
    _stateStartedMs = nowMs;
    if (!_io.setPump(false)) {
        _requested = 0;
        _fault = Fault::Io;
        _io.setAlarm(true);
    }
}

void IrrigationSafety::stop(uint32_t nowMs)
{
    _requested = 0;
    if (_state == State::Pumping) {
        stopPump(nowMs);
    } else if (_state == State::ValvePrestart) {
        if (applyValves(0)) {
            _state = State::Idle;
        } else {
            trip(Fault::Io, nowMs);
        }
    }
}

void IrrigationSafety::trip(Fault fault, uint32_t nowMs)
{
    _requested = 0;
    _fault = fault;
    ESP_LOGE(kTag, "Irrigation fault %u", static_cast<unsigned>(fault));
    stopPump(nowMs);
    _io.setAlarm(true);
}

bool IrrigationSafety::resetFault()
{
    if (!_ready || _state != State::Idle || _requested != 0 || !_io.setAlarm(false)) {
        return false;
    }
    _fault = Fault::None;
    return true;
}

void IrrigationSafety::loop(uint32_t nowMs)
{
    if (!_ready) return;
    const uint32_t elapsedMs = nowMs - _stateStartedMs;
    switch (_state) {
    case State::Idle:
    case State::ValvePrestart:
        if (_requested == 0) {
            stop(nowMs);
        } else if (_requested != _applied) {
            if (!applyValves(_requested)) {
                trip(Fault::Io, nowMs);
                return;
            }
            _state = State::ValvePrestart;
            _stateStartedMs = nowMs;
        } else if (elapsedMs >= kValvePrestartMs) {
            if (!_io.setPump(true)) {
                trip(Fault::Io, nowMs);
                return;
            }
            _state = State::Pumping;
            _stateStartedMs = nowMs;
        }
        break;

    case State::Pumping:
        if (elapsedMs >= kPumpMaxRuntimeMs) {
            trip(Fault::PumpRuntimeLimit, nowMs);
        } else if (_requested != _applied) {
            // Hold the current valves open while the pump stops.
            stopPump(nowMs);
        }
        break;

    case State::StopDelay:
        if (_io.outputState(IrrigationBoardPins::PUMP_OUTPUT)) {
            // Retry a failed pump-off before starting the valve hold timer.
            stopPump(nowMs);
        } else if (elapsedMs >= kValveStopDelayMs) {
            if (applyValves(0)) {
                _state = State::Idle;
            } else {
                trip(Fault::Io, nowMs);
            }
        }
        break;
    }
}
