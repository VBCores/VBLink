#pragma once

#include <algorithm>
#include <bitset>
#include <charconv>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <string_view>
#include <type_traits>
#include <libcanard/canard.h>
#include <voltbro/foc/group_command_1_0.hpp>

inline constexpr CanardPortID GROUP_COMMAND_PORT = 2106;

inline bool parse_motor_group(std::string_view line, voltbro_foc_group_command_1_0& group) {
    constexpr std::string_view whitespace = " \t";
    std::bitset<CANARD_NODE_ID_MAX + 1U> seen;
    group.commands.count = 0;

    while (true) {
        const auto separator = line.find('|');
        auto entry = line.substr(0, separator);
        const auto next_token = [&]() -> std::string_view {
            entry.remove_prefix(std::min(entry.find_first_not_of(whitespace), entry.size()));
            const auto token = entry.substr(0, entry.find_first_of(whitespace));
            entry.remove_prefix(token.size());
            return token;
        };
        const auto read = [&](auto& value) {
            const auto token = next_token();
            if (token.empty()) return false;
            if constexpr (std::is_floating_point_v<std::remove_reference_t<decltype(value)>>) {
                char decimal[32];
                if (token.size() >= sizeof(decimal)) return false;
                std::memcpy(decimal, token.data(), token.size());
                decimal[token.size()] = '\0';
                char* end = nullptr;
                value = std::strtof(decimal, &end);
                return end == decimal + token.size() && std::isfinite(value);
            } else {
                const auto end = token.data() + token.size();
                const auto result = std::from_chars(token.data(), end, value);
                return result.ec == std::errc{} && result.ptr == end;
            }
        };

        const auto mode = next_token();
        unsigned id = 0;
        if (group.commands.count == voltbro_foc_group_command_1_0_commands_ARRAY_CAPACITY_ ||
            !read(id) || id == 0 || id > CANARD_NODE_ID_MAX || seen[id]) {
            return false;
        }
        seen[id] = true;
        auto& node = group.commands.elements[group.commands.count];
        node.id.value = id;
        if (mode == "MIT") {
            voltbro_foc_motor_command_1_0_select_mit_(&node.command);
            node.command.mit = {};
            auto& cmd = node.command.mit;
            if (!read(cmd.pos.radian) || !read(cmd.vel.radian_per_second) ||
                !read(cmd._torq.newton_meter) || !read(cmd.pos_gain.value) || !read(cmd.vel_gain.value)) {
                return false;
            }
        } else if (mode == "SERVO") {
            voltbro_foc_motor_command_1_0_select_servo_(&node.command);
            node.command.servo = {};
            auto& cmd = node.command.servo;
            if (!read(cmd.control_type) || cmd.control_type > voltbro_foc_Servo_1_0_VOLTAGE_DIRECT ||
                !read(cmd.set_point_value)) {
                return false;
            }
            if (entry.find_first_not_of(whitespace) != entry.npos) {
                if (!read(cmd.command_idx.elements[0])) return false;
                cmd.command_idx.count = 1;
            }
        } else {
            return false;
        }
        if (entry.find_first_not_of(whitespace) != entry.npos) return false;
        ++group.commands.count;
        if (separator == line.npos) return true;
        line.remove_prefix(separator + 1U);
    }
}
