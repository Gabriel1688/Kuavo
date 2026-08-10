#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>

namespace damiao {

struct LimitParam {
    double pMax;
    double vMax;
    double tMax;
};

struct Feedback {
    int status;
    double position;
    double velocity;
    double torque;
    int t_mos;
    int t_rotor;
    uint8_t motor_id;
};

struct ParamResult {
    uint8_t rid;
    double value;
    bool is_int;
};

inline uint16_t double_to_uint(double x, double x_min, double x_max, int bits) {
    x = std::max(x_min, std::min(x, x_max));
    double span = x_max - x_min;
    return static_cast<uint16_t>(((x - x_min) / span) * ((1 << bits) - 1));
}

inline double uint_to_double(uint16_t x, double min_val, double max_val, int bits) {
    double span = max_val - min_val;
    return (static_cast<double>(x) / ((1 << bits) - 1)) * span + min_val;
}

inline std::array<uint8_t, 4> float_to_bytes(float value) {
    std::array<uint8_t, 4> bytes{};
    std::memcpy(bytes.data(), &value, sizeof(float));
    return bytes;
}

inline std::array<uint8_t, 4> uint32_to_bytes(uint32_t value) {
    std::array<uint8_t, 4> bytes{};
    std::memcpy(bytes.data(), &value, sizeof(uint32_t));
    return bytes;
}

inline float bytes_to_float(const std::array<uint8_t, 4>& bytes) {
    float value;
    std::memcpy(&value, bytes.data(), sizeof(float));
    return value;
}

inline uint32_t bytes_to_uint32(const std::array<uint8_t, 4>& bytes) {
    uint32_t value;
    std::memcpy(&value, bytes.data(), sizeof(uint32_t));
    return value;
}

inline bool is_int_param(uint8_t rid) {
    return (7 <= rid && rid <= 10) || (13 <= rid && rid <= 16) ||
           (35 <= rid && rid <= 36);
}

inline std::array<uint8_t, 8> pack_enable() {
    return {0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xfc};
}

inline std::array<uint8_t, 8> pack_disable() {
    return {0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xfd};
}

inline std::array<uint8_t, 8> pack_save_zero() {
    return {0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xfe};
}

inline std::array<uint8_t, 8> pack_clear_error() {
    return {0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xfb};
}

inline std::array<uint8_t, 8> pack_mit_control(double q, double dq, double tau,
                                               double kp, double kd,
                                               const LimitParam& limits) {
    uint16_t q_uint   = double_to_uint(q, -limits.pMax, limits.pMax, 16);
    uint16_t dq_uint  = double_to_uint(dq, -limits.vMax, limits.vMax, 12);
    uint16_t kp_uint  = double_to_uint(kp, 0.0, 500.0, 12);
    uint16_t kd_uint  = double_to_uint(kd, 0.0, 5.0, 12);
    uint16_t tau_uint = double_to_uint(tau, -limits.tMax, limits.tMax, 12);

    std::array<uint8_t, 8> data{};
    data[0] = static_cast<uint8_t>((q_uint >> 8) & 0xFF);
    data[1] = static_cast<uint8_t>(q_uint & 0xFF);
    data[2] = static_cast<uint8_t>(dq_uint >> 4);
    data[3] = static_cast<uint8_t>(((dq_uint & 0xF) << 4) | ((kp_uint >> 8) & 0xF));
    data[4] = static_cast<uint8_t>(kp_uint & 0xFF);
    data[5] = static_cast<uint8_t>(kd_uint >> 4);
    data[6] = static_cast<uint8_t>(((kd_uint & 0xF) << 4) | ((tau_uint >> 8) & 0xF));
    data[7] = static_cast<uint8_t>(tau_uint & 0xFF);
    return data;
}

inline Feedback unpack_feedback(const uint8_t data[8], const LimitParam& limits) {
    Feedback fb{};
    fb.motor_id = data[0] & 0x0F;
    fb.status   = (data[0] >> 4) & 0x0F;

    uint16_t q_uint   = (static_cast<uint16_t>(data[1]) << 8) | data[2];
    uint16_t dq_uint  = (static_cast<uint16_t>(data[3]) << 4) | (data[4] >> 4);
    uint16_t tau_uint = (static_cast<uint16_t>(data[4] & 0xF) << 8) | data[5];

    fb.position = uint_to_double(q_uint, -limits.pMax, limits.pMax, 16);
    fb.velocity = uint_to_double(dq_uint, -limits.vMax, limits.vMax, 12);
    fb.torque   = uint_to_double(tau_uint, -limits.tMax, limits.tMax, 12);
    fb.t_mos    = static_cast<int>(data[6]);
    fb.t_rotor  = static_cast<int>(data[7]);
    return fb;
}

inline std::array<uint8_t, 8> pack_query_param(uint16_t motor_id, uint8_t rid) {
    return {
        static_cast<uint8_t>(motor_id & 0xFF),
        static_cast<uint8_t>((motor_id >> 8) & 0xFF),
        0x33,
        rid,
        0x00,
        0x00,
        0x00,
        0x00
    };
}

inline std::array<uint8_t, 8> pack_write_param(uint16_t motor_id, uint8_t rid,
                                              double value) {
    std::array<uint8_t, 8> data{};
    data[0] = static_cast<uint8_t>(motor_id & 0xFF);
    data[1] = static_cast<uint8_t>((motor_id >> 8) & 0xFF);
    data[2] = 0x55;
    data[3] = rid;
    if (is_int_param(rid)) {
        auto bytes = uint32_to_bytes(static_cast<uint32_t>(value));
        std::memcpy(&data[4], bytes.data(), 4);
    } else {
        auto bytes = float_to_bytes(static_cast<float>(value));
        std::memcpy(&data[4], bytes.data(), 4);
    }
    return data;
}

inline ParamResult unpack_param_response(const uint8_t data[8]) {
    ParamResult result{};
    result.rid    = data[3];
    result.is_int = is_int_param(result.rid);
    if (result.is_int) {
        std::array<uint8_t, 4> bytes = {data[4], data[5], data[6], data[7]};
        result.value = static_cast<double>(bytes_to_uint32(bytes));
    } else {
        std::array<uint8_t, 4> bytes = {data[4], data[5], data[6], data[7]};
        result.value = static_cast<double>(bytes_to_float(bytes));
    }
    return result;
}

inline std::array<uint8_t, 8> pack_posvel(double q, double dq) {
    std::array<uint8_t, 8> data{};
    auto pb = float_to_bytes(static_cast<float>(q));
    auto vb = float_to_bytes(static_cast<float>(dq));
    std::memcpy(data.data(), pb.data(), sizeof(float));
    std::memcpy(data.data() + 4, vb.data(), sizeof(float));
    return data;
}

inline std::array<uint8_t, 8> pack_velocity(double dq) {
    std::array<uint8_t, 8> data{};
    auto vb = float_to_bytes(static_cast<float>(dq));
    std::memcpy(data.data(), vb.data(), sizeof(float));
    return data;
}

inline std::array<uint8_t, 8> pack_posforce(double q, double v_lim, double i_lim) {
    std::array<uint8_t, 8> data{};
    auto pb = float_to_bytes(static_cast<float>(q));
    uint16_t vel_u = static_cast<uint16_t>(v_lim * 100.0);
    uint16_t i_u   = static_cast<uint16_t>(i_lim * 10000.0);
    std::memcpy(data.data(), pb.data(), sizeof(float));
    data[4] = static_cast<uint8_t>(vel_u & 0xFF);
    data[5] = static_cast<uint8_t>((vel_u >> 8) & 0xFF);
    data[6] = static_cast<uint8_t>(i_u & 0xFF);
    data[7] = static_cast<uint8_t>((i_u >> 8) & 0xFF);
    return data;
}

inline constexpr uint16_t mit_can_id(uint16_t base_id) {
    return base_id;
}

inline constexpr uint16_t posvel_can_id(uint16_t base_id) {
    return base_id + 0x100;
}

inline constexpr uint16_t velocity_can_id(uint16_t base_id) {
    return base_id + 0x200;
}

inline constexpr uint16_t posforce_can_id(uint16_t base_id) {
    return base_id + 0x300;
}

inline constexpr uint16_t param_can_id() {
    return 0x7FF;
}

} // namespace damiao
