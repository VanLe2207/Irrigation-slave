#pragma once

#include <stdint.h>

class IrrigationBoardIo {
public:
    bool begin();
    bool beginPressureAdc();
    bool readPressure(float &pressureBar);
    uint16_t digitalInputMask() const;
    bool setValve(uint8_t index, bool on);
    bool setPump(bool on);
    bool setAlarm(bool on);
    bool outputState(uint8_t index) const { return _outputs[index]; }

private:
    void reportPressureReadError(const char *reason, int raw, int voltageMv,
                                 float currentMa);
    bool setOutput(uint8_t index, bool on);
    bool _ready = false;
    bool _outputs[8] = {};
    void *_pressureAdcDeviceHandle = nullptr;
    float _lastPressureBar = 0.0f;
    bool _havePressureReading = false;
    uint32_t _pressureReadErrorCount = 0;
    uint64_t _lastPressureErrorLogUs = 0;
    uint64_t _lastPressureInfoLogUs = 0;
};
