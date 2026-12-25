#include "usb_serial.h"

#include <cstring>
#include <voltbro/utils.hpp>
#include "main.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include "usbd_core.h"

extern "C" USBD_HandleTypeDef hUsbDeviceFS;

USBSerial usb_serial;

extern "C" void usb_serial_reset() {
    usb_serial.reset();
}

extern "C" void usb_serial_receive(uint32_t length) {
    usb_serial.receive(length);
}

extern "C" void usb_serial_control(uint8_t command, uint8_t* data, uint16_t length) {
    usb_serial.control(command, data, length);
}

void USBSerial::reset() {
    line_coding_ = {0x00, 0xC2, 0x01, 0, 0, 0, 8};
    received_length_ = 0;
    session_ = session_ + 1U;
}

void USBSerial::receive(uint32_t length) {
    static_assert(CDC_DATA_FS_MAX_PACKET_SIZE == std::tuple_size_v<decltype(packet_)> &&
                  APP_RX_DATA_SIZE >= CDC_DATA_FS_MAX_PACKET_SIZE);
    if (length > packet_.size()) {
        Error_Handler();
    }
    if (length == 0) {
        USBD_CDC_ReceivePacket(&hUsbDeviceFS);
    } else {
        received_length_ = length;
    }
}

void USBSerial::control(uint8_t command, uint8_t* data, uint16_t length) {
    if (length == line_coding_.size()) {
        if (command == CDC_SET_LINE_CODING) {
            std::memcpy(line_coding_.data(), data, line_coding_.size());
        } else if (command == CDC_GET_LINE_CODING) {
            std::memcpy(data, line_coding_.data(), line_coding_.size());
        }
    }
}

bool USBSerial::tx_ready() const {
    bool ready;
    CRITICAL_SECTION({
        const auto* cdc = static_cast<const USBD_CDC_HandleTypeDef*>(hUsbDeviceFS.pClassData);
        ready = hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED && cdc && cdc->TxState == 0;
    })
    return ready;
}

USBSerial::Input USBSerial::poll(std::string_view& command) {
    const uint32_t session = session_;
    if (session != active_session_) {
        active_session_ = session;
        cursor_ = end_ = used_ = 0;
        overflow_ = false;
        return Input::session_changed;
    }

    if (!tx_ready()) {
        return Input::none;
    }
    if (cursor_ == end_) {
        CRITICAL_SECTION({
            end_ = received_length_;
            cursor_ = 0;
            if (end_ != 0 && active_session_ == session_) {
                const auto* cdc = static_cast<const USBD_CDC_HandleTypeDef*>(hUsbDeviceFS.pClassData);
                std::memcpy(packet_.data(), cdc->RxBuffer, end_);
                received_length_ = 0;
                USBD_CDC_ReceivePacket(&hUsbDeviceFS);
            } else {
                end_ = 0;
            }
        })
    }

    while (cursor_ < end_) {
        const char byte = static_cast<char>(packet_[cursor_++]);
        if (byte != '\r' && byte != '\n') {
            if (used_ < line_.size()) {
                line_[used_++] = byte;
            } else {
                overflow_ = true;
            }
        } else if (used_ != 0) {
            const bool overflow = overflow_;
            command = std::string_view(line_.data(), used_);
            used_ = 0;
            overflow_ = false;
            if (overflow) {
                return Input::overflow;
            }
            const auto last = command.find_last_not_of(" \t");
            if (last != std::string_view::npos) {
                command = command.substr(0, last + 1);
                return Input::command;
            }
        }
    }
    return Input::none;
}

void USBSerial::write(std::string_view response) {
    if (response.size() > response_.size()) {
        Error_Handler();
    }
    CRITICAL_SECTION({
        const auto* cdc = static_cast<const USBD_CDC_HandleTypeDef*>(hUsbDeviceFS.pClassData);
        if (active_session_ == session_ && hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED &&
            cdc && cdc->TxState == 0) {
            std::memcpy(response_.data(), response.data(), response.size());
            CDC_Transmit_FS(response_.data(), response.size());
        }
    })
}

void USBSerial::stop() {
    USBD_Stop(&hUsbDeviceFS);
}
