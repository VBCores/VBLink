#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void usb_serial_reset(void);
void usb_serial_receive(uint32_t length);
void usb_serial_control(uint8_t command, uint8_t* data, uint16_t length);

#ifdef __cplusplus
}

#include <array>
#include <string_view>

class USBSerial {
public:
    enum class Input { none, command, overflow, session_changed };
    static constexpr size_t response_capacity = 256;

    Input poll(std::string_view& command);
    bool tx_ready() const;
    void write(std::string_view response);
    void stop();

    // Called by the CubeMX CDC callbacks in interrupt context.
    void reset();
    void receive(uint32_t length);
    void control(uint8_t command, uint8_t* data, uint16_t length);

private:
    // The CDC OUT endpoint stays disarmed until poll() copies its packet.
    volatile uint32_t session_ = 0;
    volatile uint32_t received_length_ = 0;
    uint32_t active_session_ = 0;
    std::array<uint8_t, 64> packet_{};
    size_t cursor_ = 0;
    size_t end_ = 0;
    std::array<char, 64> line_{};
    size_t used_ = 0;
    bool overflow_ = false;
    std::array<uint8_t, response_capacity> response_{};
    std::array<uint8_t, 7> line_coding_{0x00, 0xC2, 0x01, 0, 0, 0, 8};
};

extern USBSerial usb_serial;

#endif
