#include "IrrigationModbus.hpp"

#include "IrrigationBoardPins.hpp"
#include "driver/uart.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

namespace IrrigationModbus {
namespace {
constexpr char kTag[] = "irrigation_modbus";
constexpr uart_port_t kUart = UART_NUM_2;
constexpr int kBaud = 9600;
constexpr uint8_t kSlaveId = 1;
constexpr uint16_t kPressureRegister = 4;
constexpr size_t kFrameCapacity = 256;

QueueHandle_t rxQueue = nullptr;
uint8_t rxFrame[kFrameCapacity];
size_t rxSize = 0;
bool discardFrame = false;

uint16_t crc16(const uint8_t *bytes, size_t size)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < size; ++i) {
        crc ^= bytes[i];
        for (unsigned bit = 0; bit < 8; ++bit) {
            crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
        }
    }
    return crc;
}

uint16_t readWord(const uint8_t *bytes)
{
    return (static_cast<uint16_t>(bytes[0]) << 8) | bytes[1];
}

void sendResponse(uint8_t *bytes, size_t size)
{
    const uint16_t crc = crc16(bytes, size);
    bytes[size] = static_cast<uint8_t>(crc);
    bytes[size + 1] = static_cast<uint8_t>(crc >> 8);
    uart_write_bytes(kUart, bytes, size + 2);
}

void sendException(uint8_t function, Exception error)
{
    uint8_t reply[5] = {
        kSlaveId, static_cast<uint8_t>(function | 0x80), static_cast<uint8_t>(error),
    };
    sendResponse(reply, 3);
}

void processCoilRequest(const Registers &registers, uint8_t function,
                        uint16_t address, uint16_t argument)
{
    const bool reading = function == 0x01 || function == 0x02;
    const uint16_t quantity = function == 0x05 ? 1 : argument;
    const uint16_t limit = function == 0x01 ? IrrigationBoardPins::OUTPUT_COUNT
        : function == 0x02 ? IrrigationBoardPins::INPUT_COUNT : IrrigationBoardPins::VALVE_COUNT;
    if (quantity == 0 || quantity > (reading ? 2000 : 1968)) {
        sendException(function, Exception::IllegalValue);
        return;
    }
    if (address >= limit || quantity > limit - address) {
        sendException(function, Exception::IllegalAddress);
        return;
    }
    const uint16_t mask = (1U << quantity) - 1;
    if (reading) {
        const uint16_t bits = function == 0x01 ? registers.readOutputs() : registers.readInputs();
        uint8_t reply[6] = {kSlaveId, function, 1, static_cast<uint8_t>((bits >> address) & mask)};
        sendResponse(reply, 4);
        return;
    }
    if ((function == 0x05 && argument != 0x0000 && argument != 0xFF00)
        || (function == 0x0F && (rxSize != 10 || rxFrame[6] != 1))) {
        sendException(function, Exception::IllegalValue);
        return;
    }
    const uint16_t bits = function == 0x05 ? (argument == 0xFF00) : rxFrame[7] & mask;
    const Exception result = registers.writeCoils(mask << address, bits << address);
    if (result == Exception::None) {
        sendResponse(rxFrame, 6);
    } else {
        sendException(function, result);
    }
}

void processRequest(const Registers &registers)
{
    if (rxSize < 4 || rxFrame[0] != kSlaveId) return;
    const uint16_t receivedCrc = rxFrame[rxSize - 2] | (rxFrame[rxSize - 1] << 8);
    if (crc16(rxFrame, rxSize - 2) != receivedCrc) return;

    const uint8_t function = rxFrame[1];
    const bool coilAccess = function == 0x01 || function == 0x02
        || function == 0x05 || function == 0x0F;
    if (!coilAccess && function != 0x04 && function != 0x06) {
        sendException(function, Exception::IllegalFunction);
        return;
    }
    if (function == 0x0F ? rxSize < 9 : rxSize != 8) {
        sendException(function, Exception::IllegalValue);
        return;
    }
    const uint16_t address = readWord(rxFrame + 2);
    const uint16_t argument = readWord(rxFrame + 4);
    if (coilAccess) {
        processCoilRequest(registers, function, address, argument);
        return;
    }
    if (function == 0x06) {
        const Exception result = registers.write(address, argument);
        if (result == Exception::None) {
            sendResponse(rxFrame, 6);
        } else {
            sendException(function, result);
        }
        return;
    }

    if (argument == 0 || argument > 125) {
        sendException(function, Exception::IllegalValue);
        return;
    }
    if (address != kPressureRegister || argument != 1) {
        sendException(function, Exception::IllegalAddress);
        return;
    }
    const uint16_t pressure = registers.readPressure();
    uint8_t reply[7] = {
        kSlaveId, function, 2, static_cast<uint8_t>(pressure >> 8),
        static_cast<uint8_t>(pressure),
    };
    sendResponse(reply, 5);
}
}  // namespace

bool begin()
{
    const int directionPin = IrrigationBoardPins::RS485_DE_RE;
    uart_config_t config = {};
    config.baud_rate = kBaud;
    config.data_bits = UART_DATA_8_BITS;
    config.parity = UART_PARITY_DISABLE;
    config.stop_bits = UART_STOP_BITS_1;
    config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    config.source_clk = UART_SCLK_DEFAULT;

    esp_err_t err = uart_driver_install(kUart, 512, 256, 20, &rxQueue, 0);
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "UART driver install failed: %s", esp_err_to_name(err));
        return false;
    }

    err = uart_param_config(kUart, &config);
    if (err == ESP_OK) {
        err = uart_set_pin(kUart, IrrigationBoardPins::RS485_TX,
                           IrrigationBoardPins::RS485_RX, directionPin, UART_PIN_NO_CHANGE);
    }
    if (err == ESP_OK) {
        // Suppress local TX echo even with an auto-direction transceiver.
        // An echoed FC05 response would otherwise look like a fresh command.
        err = uart_set_mode(kUart, UART_MODE_RS485_HALF_DUPLEX);
    }
    if (err == ESP_OK) {
        // A UART RX timeout marks the inter-frame silence independently of task timing.
        err = uart_set_rx_timeout(kUart, 4);
    }
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "UART setup failed: %s", esp_err_to_name(err));
        uart_driver_delete(kUart);
        rxQueue = nullptr;
        return false;
    }

    uart_set_always_rx_timeout(kUart, true);
    ESP_LOGI(kTag, "RTU slave ID %u, %d 8N1, TX GPIO%d, RX GPIO%d, DE/RE %d",
             kSlaveId, kBaud, IrrigationBoardPins::RS485_TX,
             IrrigationBoardPins::RS485_RX, directionPin);
    return true;
}

void poll(const Registers &registers)
{
    uart_event_t event = {};
    if (xQueueReceive(rxQueue, &event, pdMS_TO_TICKS(10)) != pdTRUE) return;

    switch (event.type) {
    case UART_DATA:
        // A single UART_DATA event carries at most one hardware FIFO of data.
        if (discardFrame || event.size > sizeof(rxFrame) - rxSize) {
            discardFrame = true;
            uint8_t unused[kFrameCapacity];
            uart_read_bytes(kUart, unused, event.size, 0);
        } else {
            const int read = uart_read_bytes(kUart, rxFrame + rxSize, event.size, 0);
            if (read == static_cast<int>(event.size)) {
                rxSize += event.size;
            } else {
                discardFrame = true;
            }
        }
        if (event.timeout_flag) {
            if (!discardFrame) processRequest(registers);
            discardFrame = false;
            rxSize = 0;
        }
        break;

    case UART_FIFO_OVF:
    case UART_BUFFER_FULL:
        uart_flush_input(kUart);
        xQueueReset(rxQueue);
        rxSize = 0;
        discardFrame = false;
        break;

    case UART_FRAME_ERR:
    case UART_PARITY_ERR:
    case UART_BREAK:
        discardFrame = true;
        break;

    default:
        break;
    }
}

}  // namespace IrrigationModbus
