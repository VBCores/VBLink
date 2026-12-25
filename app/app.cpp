#include "app.h"
#include "config.hpp"
#include "fdcan.h"
#include "motor_commands.hpp"
#include "tim.h"
#include "usart.h"
#include "usb_serial.h"

#include <algorithm>
#include <charconv>
#include <cstring>
#include <cstdio>
#include <string_view>
#include <cyphal/cyphal.h>
#include <cyphal/providers/G4CAN.h>
#include <cyphal/allocators/o1/o1_allocator.h>
#include <uavcan/node/Heartbeat_1_0.hpp>
#include <voltbro/utils.hpp>

namespace {
volatile uint64_t millis_tick = 0;
volatile bool timers_started = false;
millis reboot_requested_at = 0;
bool reboot_requested = false;

// Called with interrupts disabled. Consume UIF here if the IRQ cannot run.
uint64_t read_millis() {
    if (__HAL_TIM_GET_FLAG(&htim7, TIM_FLAG_UPDATE) != RESET) {
        __HAL_TIM_CLEAR_FLAG(&htim7, TIM_FLAG_UPDATE);
        millis_tick = millis_tick + 1U;
    }
    return millis_tick;
}

millis millis_32() {
    millis value;
    CRITICAL_SECTION({
        value = static_cast<millis>(read_millis());
    })
    return value;
}

micros micros_64() {
    uint64_t tick;
    uint32_t counter;
    CRITICAL_SECTION({
        do {
            tick = read_millis();
            counter = __HAL_TIM_GET_COUNTER(&htim7);
        } while (__HAL_TIM_GET_FLAG(&htim7, TIM_FLAG_UPDATE) != RESET);
    })
    return tick * 1000U + counter;
}

void process_command(VBLinkConfigManager& config, CyphalInterface& cyphal, uint8_t running_node_id,
                     std::string_view command, bool overflow) {
    const auto first_word = command.substr(0, command.find_first_of(" \t|"));
    if (!overflow && (first_word == "MIT" || first_word == "SERVO")) {
        static voltbro_foc_group_command_1_0 group{};
        static CanardTransferID transfer_id = 0;
        if (!parse_motor_group(command, group)) {
            usb_serial.write("ERROR invalid motor command\r\n");
        } else if (!running_node_id) {
            usb_serial.write("ERROR set node_id and APPLY\r\n");
        } else {
            cyphal.send_msg(&group, GROUP_COMMAND_PORT, &transfer_id, 100'000);
            usb_serial.write("OK\r\n");
        }
        return;
    }

    auto& base = config.get_config().base;
    const char* reply = "ERROR unknown command\r\n";
    char response[USBSerial::response_capacity];
    char* output = response;
    int size = 0;
    if (overflow || command.size() > 64) {
        reply = "ERROR command too long\r\n";
    } else if (command == "INFO") {
        size = std::snprintf(output, sizeof(response),
            "device:vblink\r\nname:%s\r\nnode_id:%u\r\nnominal_baud:%u\r\ndata_baud:%u\r\n"
            "serial_baud:%lu\r\nstorage:flash\r\nactive_node_id:%u\r\nwas_configured:%u\r\n",
            base.name, unsigned(base.node_id), unsigned(base.fdcan_nominal_baud),
            unsigned(base.fdcan_data_baud), static_cast<unsigned long>(base.serial_baud),
            unsigned(running_node_id), unsigned(base.was_configured));
    } else if (command == "HELP") {
        reply = "INFO HELP CONFIG EXIT RESET SAVE APPLY\r\n"
                "name node_id nominal_baud data_baud serial_baud\r\n"
                "<parameter>:? to read; CONFIG then <parameter>:<value> to edit\r\n"
                "MIT <id> <pos> <vel> <torq> <kp> <kd> | SERVO <id> <type> <value> [idx]\r\n";
    } else if (command == "CONFIG") {
        config.begin();
        reply = "CONFIG OK\r\n";
    } else if (command == "EXIT") {
        config.discard();
        reply = "EXIT OK\r\n";
    } else if (command == "RESET") {
        if (config.is_editing()) {
            config.reset();
            reply = "RESET OK\r\n";
        } else {
            reply = "ERROR enter CONFIG\r\n";
        }
    } else if (command == "SAVE" || command == "APPLY") {
        if (command == "SAVE" && !config.is_editing()) {
            reply = "ERROR enter CONFIG\r\n";
        } else if (!config.commit()) {
            reply = "ERROR config write failed\r\n";
        } else if (command == "APPLY") {
            reboot_requested = true;
            reboot_requested_at = millis_32();
            reply = "APPLY OK\r\n";
        } else {
            reply = "SAVE OK\r\n";
        }
    } else if (const auto colon = command.find(':'); colon != command.npos) {
        const auto key = command.substr(0, colon);
        const auto value = command.substr(colon + 1);
        uint32_t number = 0;
        const auto parsed = std::from_chars(value.data(), value.data() + value.size(), number);
        const bool valid_number = parsed.ec == std::errc{} && parsed.ptr == value.data() + value.size();
        if (key == "name" || key == "node_id" || key == "nominal_baud" ||
            key == "data_baud" || key == "serial_baud") {
            if (value == "?") {
                if (key == "name") {
                    size = std::snprintf(output, sizeof(response), "name:%s\r\n", base.name);
                } else {
                    if (key == "node_id") number = base.node_id;
                    else if (key == "nominal_baud") number = base.fdcan_nominal_baud;
                    else if (key == "data_baud") number = base.fdcan_data_baud;
                    else number = base.serial_baud;
                    size = std::snprintf(output, sizeof(response), "%.*s:%lu\r\n",
                        int(key.size()), key.data(), static_cast<unsigned long>(number));
                }
            } else if (!config.is_editing()) {
                reply = "ERROR enter CONFIG\r\n";
            } else {
                auto candidate = base;
                bool parsed_parameter = true;
                if (key == "name" && !value.empty() && value.size() < sizeof(candidate.name) &&
                    std::all_of(value.begin(), value.end(), [](char ch) { return ch >= ' ' && ch <= '~'; })) {
                    std::memset(candidate.name, 0, sizeof(candidate.name));
                    std::memcpy(candidate.name, value.data(), value.size());
                } else if (valid_number && key == "serial_baud") {
                    candidate.serial_baud = number;
                } else if (valid_number && number <= UINT8_MAX && key != "name") {
                    if (key == "node_id") candidate.node_id = number;
                    else if (key == "nominal_baud") candidate.fdcan_nominal_baud = number;
                    else if (key == "data_baud") candidate.fdcan_data_baud = number;
                } else {
                    parsed_parameter = false;
                }
                if (parsed_parameter && candidate.node_id < 127 && voltbro_base_config_valid(&candidate)) {
                    base = candidate;
                    config.mark_changed();
                    size = std::snprintf(output, sizeof(response), "%.*s OK\r\n", int(command.size()), command.data());
                } else {
                    reply = "ERROR invalid value\r\n";
                }
            }
        }
    }
    if (size == 0) {
        size = std::snprintf(output, sizeof(response), "%s", reply);
    }
    if (size < 0 || static_cast<size_t>(size) >= sizeof(response)) {
        Error_Handler();
    }
    usb_serial.write(std::string_view(response, size));
}
} // namespace

extern "C" void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef* timer) {
    if (timer->Instance == TIM7) {
        millis_tick = millis_tick + 1U;
    } else if (timer->Instance == TIM2) {
        HAL_GPIO_TogglePin(HEARTBEAT_GPIO_Port, HEARTBEAT_Pin);
    }
}

extern "C" void HAL_Delay(uint32_t delay) {
    if (!timers_started) {
        const auto start = HAL_GetTick();
        while (HAL_GetTick() - start < delay) {}
        return;
    }
    const auto start = millis_32();
    while (millis_32() - start < delay) {}
}

extern "C" void app() {
    __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE);
    __HAL_TIM_CLEAR_FLAG(&htim7, TIM_FLAG_UPDATE);
    HAL_IMPORTANT(HAL_TIM_Base_Start_IT(&htim2))
    HAL_IMPORTANT(HAL_TIM_Base_Start_IT(&htim7))
    timers_started = true;

    // STM32G474RBT3, 128 KiB, dual bank, no bank swap.
    if (FLASH_SIZE != 128U * 1024U || !(FLASH->OPTR & FLASH_OPTR_DBANK) ||
        (SYSCFG->MEMRMP & SYSCFG_MEMRMP_FB_MODE)) {
        Error_Handler();
    }
    FlashStorage flash{FLASH_BANK_2, 0x08050000, 32};
    VBLinkConfigManager config{flash, default_config};
    if (!config.load() || config.get_config().base.node_id >= 127) {
        config.reset();
    }
    const auto& base = config.get_committed_config().base;
    const uint8_t running_node_id = base.node_id;

    huart2.Init.BaudRate = base.serial_baud;
    HAL_IMPORTANT(HAL_UART_Init(&huart2))
    hfdcan1.Init.NominalPrescaler = voltbro_can_nominal_prescaler(base.fdcan_nominal_baud);
    hfdcan1.Init.DataPrescaler = voltbro_can_data_prescaler(base.fdcan_data_baud);
    HAL_IMPORTANT(HAL_FDCAN_Init(&hfdcan1))
    HAL_IMPORTANT(HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
                                               FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE))
    HAL_IMPORTANT(HAL_FDCAN_ConfigTxDelayCompensation(&hfdcan1,
        hfdcan1.Init.DataTimeSeg1 * hfdcan1.Init.DataPrescaler, 0))
    HAL_IMPORTANT(HAL_FDCAN_EnableTxDelayCompensation(&hfdcan1))
    HAL_IMPORTANT(HAL_FDCAN_Start(&hfdcan1))

    // A group of 64 MIT commands takes 24 CAN FD frames. Leave arena space for
    // full-size frame allocations and the heartbeat.
    constexpr size_t queue_size = 40;
    static_assert((voltbro_foc_group_command_1_0_SERIALIZATION_BUFFER_SIZE_BYTES_ + 2U + 62U) / 63U
                  < queue_size);
    alignas(std::max_align_t) static std::byte cyphal_storage[
        sizeof(CyphalInterface) + sizeof(G4CAN) + sizeof(O1Allocator)];
    alignas(O1HEAP_ALIGNMENT) static std::byte queue_storage[
        static_cast<size_t>(queue_size * sizeof(CanardTxQueueItem) * QUEUE_SIZE_MULT)];
    const UtilityConfig utilities(micros_64, Error_Handler);
    auto* cyphal = CyphalInterface::create_bss<G4CAN, O1Allocator>(
        cyphal_storage, running_node_id ? running_node_id : CANARD_NODE_ID_UNSET,
        &hfdcan1, queue_size, utilities, queue_storage);

    CanardTransferID heartbeat_transfer_id = 0;
    uint64_t heartbeat_at = 0;
    while (true) {
        const auto now = micros_64();
        if (running_node_id && now - heartbeat_at >= 1'000'000) {
            heartbeat_at = now;
            const uavcan_node_Heartbeat_1_0 heartbeat{
                .uptime = static_cast<uint32_t>(now / 1'000'000),
                .health = {uavcan_node_Health_1_0_NOMINAL},
                .mode = {uavcan_node_Mode_1_0_OPERATIONAL},
                .vendor_specific_status_code = 0,
            };
            cyphal->send_msg(&heartbeat, uavcan_node_Heartbeat_1_0_FIXED_PORT_ID_,
                             &heartbeat_transfer_id, 200'000);
        }
        cyphal->process_canard_rx(false);
        cyphal->process_canard_tx(false);
        cyphal->update_fdcan_status();
        FDCAN_TxEventFifoTypeDef tx_event;
        if ((hfdcan1.Instance->TXEFS & FDCAN_TXEFS_EFFL) != 0) {
            HAL_FDCAN_GetTxEvent(&hfdcan1, &tx_event);
        }
        if (reboot_requested) {
            if (usb_serial.tx_ready() || millis_32() - reboot_requested_at >= 250) {
                usb_serial.stop();
                HAL_Delay(25);
                HAL_NVIC_SystemReset();
            }
        } else if (!cyphal->has_unsent_frames()) {
            // Let CDC apply backpressure until the CAN queue can hold a whole group.
            std::string_view command;
            const auto input = usb_serial.poll(command);
            if (input == USBSerial::Input::session_changed) {
                config.discard();
            } else if (input != USBSerial::Input::none) {
                process_command(config, *cyphal, running_node_id, command,
                                input == USBSerial::Input::overflow);
            }
        }
    }
}
