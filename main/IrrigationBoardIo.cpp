#include "IrrigationBoardIo.hpp"

#include "IrrigationBoardPins.hpp"

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <math.h>

namespace {

constexpr uint16_t kAds1115Address = 0x48;
constexpr uint8_t kAds1115ConversionRegister = 0x00;
constexpr uint8_t kAds1115ConfigRegister = 0x01;
// OS=1, MUX=A0-GND, PGA=+/-6.144V, single-shot, 128SPS, comparator disabled.
constexpr uint16_t kAds1115A0SingleShotConfig = 0xC183;
constexpr uint32_t kAds1115ConversionTimeoutMs = 30;
// RTOS tick is 10 ms in this product, so use a whole tick per poll.
constexpr uint32_t kAds1115PollIntervalMs = 10;
constexpr unsigned kPressureSamples = 4;
constexpr float kPressureMillivoltsPerCount = 0.1875f;
// VIIS calculates mA as volts / 0.24, i.e. 0.24 kOhm = 240 Ohm.
constexpr float kPressureShuntKOhm = 0.24f;
constexpr float kPressureCurrentMinMa = 3.5f;
constexpr float kPressureCurrentMaxMa = 20.5f;
constexpr float kPressureFullScaleBar = 10.0f;

bool ads1115WriteRegister(i2c_master_dev_handle_t device, uint8_t reg, uint16_t value)
{
    const uint8_t bytes[] = {
        reg,
        static_cast<uint8_t>(value >> 8),
        static_cast<uint8_t>(value & 0xFF),
    };
    return i2c_master_transmit(device, bytes, sizeof(bytes), 100) == ESP_OK;
}

bool ads1115ReadRegister(i2c_master_dev_handle_t device, uint8_t reg, uint16_t &value)
{
    uint8_t bytes[2] = {};
    if (i2c_master_transmit_receive(device, &reg, 1, bytes, sizeof(bytes), 100) != ESP_OK) {
        return false;
    }
    value = static_cast<uint16_t>((static_cast<uint16_t>(bytes[0]) << 8) | bytes[1]);
    return true;
}

gpio_num_t outputPin(uint8_t index)
{
    return static_cast<gpio_num_t>(IrrigationBoardPins::OUTPUTS[index]);
}

const char *outputName(uint8_t index)
{
    static const char *const names[] = {
        "valve_01", "valve_02", "valve_03", "valve_04",
        "valve_05", "valve_06", "pump", "alarm",
    };
    return index < IrrigationBoardPins::OUTPUT_COUNT ? names[index] : "unknown";
}

}  // namespace

bool IrrigationBoardIo::begin()
{
    uint64_t inputMask = 0;
    uint64_t outputMask = 0;
    for (uint8_t i = 0; i < IrrigationBoardPins::INPUT_COUNT; ++i) {
        inputMask |= (1ULL << IrrigationBoardPins::INPUTS[i]);
    }
    for (uint8_t i = 0; i < IrrigationBoardPins::OUTPUT_COUNT; ++i) {
        outputMask |= (1ULL << IrrigationBoardPins::OUTPUTS[i]);
        _outputs[i] = false;
        // Preload the output latch low before enabling the output drivers.
        gpio_set_level(outputPin(i), 0);
        ESP_LOGI("irrigation_io", "output map relay=%u name=%s gpio=%d",
                 static_cast<unsigned>(i + 1), outputName(i),
                 static_cast<int>(IrrigationBoardPins::OUTPUTS[i]));
    }

    gpio_config_t outputConfig = {};
    outputConfig.pin_bit_mask = outputMask;
    outputConfig.mode = GPIO_MODE_OUTPUT;
    outputConfig.pull_up_en = GPIO_PULLUP_DISABLE;
    outputConfig.pull_down_en = GPIO_PULLDOWN_DISABLE;
    outputConfig.intr_type = GPIO_INTR_DISABLE;
    if (gpio_config(&outputConfig) != ESP_OK) {
        return false;
    }

    _ready = true;
    bool outputsOff = true;
    for (uint8_t i = 0; i < IrrigationBoardPins::OUTPUT_COUNT; ++i) {
        outputsOff = setOutput(i, false) && outputsOff;
    }

    gpio_config_t inputConfig = {};
    inputConfig.pin_bit_mask = inputMask;
    inputConfig.mode = GPIO_MODE_INPUT;
    inputConfig.pull_up_en = GPIO_PULLUP_DISABLE;
    inputConfig.pull_down_en = GPIO_PULLDOWN_DISABLE;
    inputConfig.intr_type = GPIO_INTR_DISABLE;
    _ready = outputsOff && gpio_config(&inputConfig) == ESP_OK;
    return _ready;
}

uint16_t IrrigationBoardIo::digitalInputMask() const
{
    uint16_t mask = 0;
    if (_ready) {
        for (uint8_t i = 0; i < IrrigationBoardPins::INPUT_COUNT; ++i) {
            if (gpio_get_level(static_cast<gpio_num_t>(IrrigationBoardPins::INPUTS[i]))) {
                mask |= 1U << i;
            }
        }
    }
    return mask;
}

bool IrrigationBoardIo::beginPressureAdc()
{
    i2c_master_bus_config_t busConfig = {};
    busConfig.i2c_port = I2C_NUM_0;
    busConfig.sda_io_num = static_cast<gpio_num_t>(IrrigationBoardPins::PRESSURE_I2C_SDA_GPIO);
    busConfig.scl_io_num = static_cast<gpio_num_t>(IrrigationBoardPins::PRESSURE_I2C_SCL_GPIO);
    busConfig.clk_source = I2C_CLK_SRC_DEFAULT;
    busConfig.glitch_ignore_cnt = 7;
    busConfig.intr_priority = 0;
    busConfig.trans_queue_depth = 0;
    busConfig.flags.enable_internal_pullup = true;

    i2c_master_bus_handle_t bus = nullptr;
    esp_err_t err = i2c_new_master_bus(&busConfig, &bus);
    if (err != ESP_OK) {
        ESP_LOGE("irrigation_io", "ADS1115 I2C bus init failed SDA=GPIO%d SCL=GPIO%d err=%s",
                 IrrigationBoardPins::PRESSURE_I2C_SDA_GPIO,
                 IrrigationBoardPins::PRESSURE_I2C_SCL_GPIO, esp_err_to_name(err));
        return false;
    }

    i2c_device_config_t deviceConfig = {};
    deviceConfig.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    deviceConfig.device_address = kAds1115Address;
    deviceConfig.scl_speed_hz = 100000;
    i2c_master_dev_handle_t device = nullptr;
    err = i2c_master_bus_add_device(bus, &deviceConfig, &device);
    if (err != ESP_OK) {
        ESP_LOGE("irrigation_io", "ADS1115 device setup failed: %s", esp_err_to_name(err));
        i2c_del_master_bus(bus);
        return false;
    }
    err = i2c_master_probe(bus, kAds1115Address, 100);
    if (err != ESP_OK) {
        ESP_LOGE("irrigation_io", "ADS1115 not responding at 0x%02X: %s",
                 kAds1115Address, esp_err_to_name(err));
        i2c_master_bus_rm_device(device);
        i2c_del_master_bus(bus);
        return false;
    }

    _pressureAdcDeviceHandle = device;
    ESP_LOGI("irrigation_io", "ADS1115 ready address=0x%02X input=A0 gain=2/3 resolution=16bit SDA=GPIO%d SCL=GPIO%d",
             kAds1115Address, IrrigationBoardPins::PRESSURE_I2C_SDA_GPIO,
             IrrigationBoardPins::PRESSURE_I2C_SCL_GPIO);
    return true;
}

bool IrrigationBoardIo::readPressure(float &pressureBar)
{
    if (!_pressureAdcDeviceHandle) {
        reportPressureReadError("ADS1115 handle unavailable", -1, -1, NAN);
        return false;
    }
    i2c_master_dev_handle_t device =
        static_cast<i2c_master_dev_handle_t>(_pressureAdcDeviceHandle);
    int32_t rawSum = 0;
    int16_t rawMin = INT16_MAX;
    int16_t rawMax = INT16_MIN;
    for (unsigned sample = 0; sample < kPressureSamples; ++sample) {
        if (!ads1115WriteRegister(device, kAds1115ConfigRegister,
                                  kAds1115A0SingleShotConfig)) {
            reportPressureReadError("ADS1115 conversion start failed", -1, -1, NAN);
            pressureBar = _lastPressureBar;
            return false;
        }

        bool conversionReady = false;
        uint16_t config = 0;
        for (uint32_t waitedMs = 0; waitedMs < kAds1115ConversionTimeoutMs;
             waitedMs += kAds1115PollIntervalMs) {
            vTaskDelay(pdMS_TO_TICKS(kAds1115PollIntervalMs));
            if (!ads1115ReadRegister(device, kAds1115ConfigRegister, config)) {
                reportPressureReadError("ADS1115 conversion status read failed", -1, -1, NAN);
                pressureBar = _lastPressureBar;
                return false;
            }
            if (config & 0x8000) {
                conversionReady = true;
                break;
            }
        }
        if (!conversionReady) {
            reportPressureReadError("ADS1115 conversion timeout", -1, -1, NAN);
            pressureBar = _lastPressureBar;
            return false;
        }

        uint16_t conversion = 0;
        if (!ads1115ReadRegister(device, kAds1115ConversionRegister, conversion)) {
            reportPressureReadError("ADS1115 A0 conversion read failed", -1, -1, NAN);
            pressureBar = _lastPressureBar;
            return false;
        }
        const int16_t raw = static_cast<int16_t>(conversion);
        if (raw < 0) {
            reportPressureReadError("ADS1115 A0 returned negative single-ended sample",
                                    raw, -1, NAN);
            pressureBar = _lastPressureBar;
            return false;
        }
        rawSum += raw;
        if (raw < rawMin) rawMin = raw;
        if (raw > rawMax) rawMax = raw;
    }

    const int32_t rawAverage = (rawSum + static_cast<int32_t>(kPressureSamples / 2U))
                               / static_cast<int32_t>(kPressureSamples);
    const float voltageV = rawAverage * kPressureMillivoltsPerCount / 1000.0f;
    const int voltageMv = static_cast<int>(voltageV * 1000.0f + 0.5f);
    const float currentMa = voltageV / kPressureShuntKOhm;
    if (!isfinite(currentMa) || currentMa < kPressureCurrentMinMa
        || currentMa > kPressureCurrentMaxMa) {
        reportPressureReadError("ADS1115 current outside expected 4-20mA range",
                                static_cast<int>(rawAverage), voltageMv, currentMa);
        pressureBar = _lastPressureBar;
        return false;
    }

    const float clampedCurrentMa = fminf(20.0f, fmaxf(4.0f, currentMa));
    const float pressure = (clampedCurrentMa - 4.0f)
                           * (kPressureFullScaleBar / 16.0f);

    const bool changed = !_havePressureReading || fabsf(pressure - _lastPressureBar) >= 0.1f;
    _lastPressureBar = pressure;
    _havePressureReading = true;
    pressureBar = pressure;
    const uint64_t nowUs = static_cast<uint64_t>(esp_timer_get_time());
    if (changed || !_lastPressureInfoLogUs
        || nowUs - _lastPressureInfoLogUs >= 10000000ULL) {
        ESP_LOGI("irrigation_io", "pressure sample ADS1115 A0 raw_avg=%ld raw_min=%d raw_max=%d voltage=%dmV current=%.2fmA pressure=%.2fbar",
                 static_cast<long>(rawAverage), rawMin, rawMax, voltageMv,
                 static_cast<double>(currentMa), static_cast<double>(pressure));
        _lastPressureInfoLogUs = nowUs;
    }
    if (_pressureReadErrorCount) {
        ESP_LOGI("irrigation_io", "AI1 pressure input recovered after %lu invalid sample(s)",
                 static_cast<unsigned long>(_pressureReadErrorCount));
        _pressureReadErrorCount = 0;
        _lastPressureErrorLogUs = 0;
    }
    return true;
}

void IrrigationBoardIo::reportPressureReadError(
    const char *reason, int raw, int voltageMv, float currentMa)
{
    if (_pressureReadErrorCount < UINT32_MAX) {
        ++_pressureReadErrorCount;
    }
    const uint64_t nowUs = static_cast<uint64_t>(esp_timer_get_time());
    if (_lastPressureErrorLogUs
        && nowUs - _lastPressureErrorLogUs < 5000000ULL) {
        return;
    }
    ESP_LOGW("irrigation_io", "pressure read diagnostic: %s ADS1115=0x%02X input=A0 SDA=GPIO%d SCL=GPIO%d raw=%d voltage=%dmV current=%.2fmA invalid_count=%lu; telemetry pressure=null",
             reason ? reason : "unknown error", kAds1115Address,
             IrrigationBoardPins::PRESSURE_I2C_SDA_GPIO,
             IrrigationBoardPins::PRESSURE_I2C_SCL_GPIO,
             raw, voltageMv, static_cast<double>(currentMa),
             static_cast<unsigned long>(_pressureReadErrorCount));
    _lastPressureErrorLogUs = nowUs;
}

bool IrrigationBoardIo::setOutput(uint8_t index, bool on)
{
    if (!_ready || index >= IrrigationBoardPins::OUTPUT_COUNT) {
        return false;
    }
    const bool changed = _outputs[index] != on;
    const int level = on ? 1 : 0;
    const esp_err_t err = gpio_set_level(outputPin(index), level);
    if (err != ESP_OK) {
        ESP_LOGE(
            "irrigation_io",
            "GPIO write failed relay=%u name=%s output=%u gpio=%d level=%d err=%s",
            static_cast<unsigned>(index + 1), outputName(index),
            static_cast<unsigned>(index),
            static_cast<int>(IrrigationBoardPins::OUTPUTS[index]), level,
            esp_err_to_name(err));
        return false;
    }

    _outputs[index] = on;
    if (changed) {
        ESP_LOGI(
            "irrigation_io",
            "GPIO output changed relay=%u name=%s output=%u gpio=%d state=%s level=%d result=ok feedback=not_available",
            static_cast<unsigned>(index + 1), outputName(index),
            static_cast<unsigned>(index),
            static_cast<int>(IrrigationBoardPins::OUTPUTS[index]),
            on ? "ON" : "OFF", level);
    }
    return true;
}

bool IrrigationBoardIo::setValve(uint8_t index, bool on)
{
    if (index >= IrrigationBoardPins::VALVE_COUNT) {
        return false;
    }
    return setOutput(index, on);
}

bool IrrigationBoardIo::setPump(bool on)
{
    return setOutput(IrrigationBoardPins::PUMP_OUTPUT, on);
}

bool IrrigationBoardIo::setAlarm(bool on)
{
    return setOutput(IrrigationBoardPins::ALARM_OUTPUT, on);
}
