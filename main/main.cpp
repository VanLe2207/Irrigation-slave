#include <atomic>

#include "IrrigationBoardIo.hpp"
#include "IrrigationBoardPins.hpp"
#include "IrrigationModbus.hpp"
#include "IrrigationSafety.hpp"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace {
using IrrigationModbus::Exception;

constexpr char kTag[] = "irrigation_slave";
constexpr uint16_t kPressureUnavailable = 0xFFFF;
constexpr uint32_t kCommandTimeoutMs = 3000;
constexpr uint32_t kPressurePollMs = 250;

IrrigationBoardIo board;
IrrigationSafety safety(board);
std::atomic<uint16_t> pressureCentibar{kPressureUnavailable};
bool armed = false;
uint32_t lastCommandMs = 0;

uint32_t nowMs()
{
    return static_cast<uint32_t>(esp_timer_get_time() / 1000);
}

void checkCommandTimeout(uint32_t now)
{
    if (armed && now - lastCommandMs >= kCommandTimeoutMs) {
        armed = false;
        safety.stop(now);
        ESP_LOGW(kTag, "Control command timed out; stopped irrigation");
    }
}

void samplePressure(void *)
{
    if (board.beginPressureAdc()) {
        for (;;) {
            float bar = 0;
            const uint16_t sample = board.readPressure(bar)
                ? static_cast<uint16_t>(bar * 100.0f + 0.5f) : kPressureUnavailable;
            pressureCentibar.store(sample, std::memory_order_relaxed);
            vTaskDelay(pdMS_TO_TICKS(kPressurePollMs));
        }
    }
    vTaskDelete(nullptr);
}

uint16_t readOutputs()
{
    uint16_t outputs = 0;
    for (uint8_t i = 0; i < IrrigationBoardPins::OUTPUT_COUNT; ++i) {
        if (board.outputState(i)) outputs |= 1U << i;
    }
    return outputs;
}

uint16_t readInputs()
{
    return board.digitalInputMask();
}

uint16_t readPressureRegister()
{
    return pressureCentibar.load(std::memory_order_relaxed);
}

Exception writeRegister(uint16_t address, uint16_t value)
{
    if (address != 1) return Exception::IllegalAddress;
    if (value != 1) return Exception::IllegalValue;
    if (!safety.ready()) return Exception::SlaveFailure;
    if (safety.fault() == IrrigationSafety::Fault::None) return Exception::None;
    return safety.resetFault() ? Exception::None : Exception::SlaveBusy;
}

Exception writeCoils(uint16_t selection, uint16_t values)
{
    if (!safety.ready()) return Exception::SlaveFailure;

    const uint32_t now = nowMs();
    checkCommandTimeout(now);
    constexpr uint16_t allValves = (1U << IrrigationBoardPins::VALVE_COUNT) - 1;
    if (!armed && (selection != allValves || values != 0)) return Exception::SlaveBusy;
    const uint16_t value = (safety.requestedValves() & ~selection) | values;
    if (value == 0) {
        safety.stop(now);
        armed = safety.fault() == IrrigationSafety::Fault::None;
    } else if (!safety.requestValves(value)) {
        return Exception::SlaveBusy;
    }
    lastCommandMs = now;
    return Exception::None;
}
}  // namespace

extern "C" void app_main()
{
    if (!safety.begin()) {
        ESP_LOGE(kTag, "Board I/O initialization failed");
    } else if (xTaskCreate(samplePressure, "pressure_adc", 4096, nullptr,
                           tskIDLE_PRIORITY + 1, nullptr) != pdPASS) {
        ESP_LOGE(kTag, "Could not start pressure sampling");
    }

    if (!IrrigationModbus::begin()) return;
    const IrrigationModbus::Registers registers = {
        readOutputs, readInputs, readPressureRegister, writeRegister, writeCoils,
    };
    for (;;) {
        const uint32_t now = nowMs();
        checkCommandTimeout(now);
        safety.loop(now);
        if (safety.fault() != IrrigationSafety::Fault::None) armed = false;
        IrrigationModbus::poll(registers);
    }
}
