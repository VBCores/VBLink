#pragma once

#include <voltbro/config/config_manager.hpp>
#include <voltbro/storage/flash.hpp>

struct __attribute__((packed)) VBLinkConfig {
    static constexpr uint32_t TYPE_ID = 0x56424C01; // VBL, schema 1
    uint32_t type_id = TYPE_ID;

    bool are_required_params_set(const BaseConfigData& base) const {
        return type_id == TYPE_ID && base.node_id > 0 && base.node_id < 127;
    }
};

inline constexpr BaseConfigData default_config{
    .type_id = VOLTBRO_BASE_CONFIG_TYPE_ID,
    .serial_baud = VOLTBRO_DEFAULT_SERIAL_BAUD,
    .node_id = 0,
    .fdcan_nominal_baud = VOLTBRO_DEFAULT_CAN_NOMINAL_BAUD,
    .fdcan_data_baud = VOLTBRO_DEFAULT_CAN_DATA_BAUD,
    .was_configured = false,
    .name = "vblink",
};

using VBLinkConfigManager = ConfigManager<VBLinkConfig, FlashStorage>;
using VBLinkConfigData = VBLinkConfigManager::Data;

static_assert(sizeof(VBLinkConfigData) == 32);
