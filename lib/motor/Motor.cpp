#include "Motor.h"
#include <mercury_shm.h>
#include "common/Config.h"
#include "spdlog/spdlog.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <utility/Utility.h>

Motor::Motor(MotorType motor_type, uint32_t device_id)
    : m_deviceId(device_id),
      m_motorType(motor_type),
      m_status(0),
      m_stateQ(0.0),
      m_stateDq(0.0),
      m_stateTau(0.0),
      m_stateTmos(0),
      m_stateTrotor(0) {
    m_canHandle = std::make_shared<CAN>(device_id);
    m_observer.wantedIP = Config::instance().motor().observerIp;
    m_observer.packetHandler = &Motor::packetTrampoline;
    m_observer.packetCtx     = this;
    m_canHandle->registrateCallback(m_deviceId, m_observer);
}

void Motor::setEnabled(bool enabled) { m_enabled.store(enabled); }

double Motor::getParam(int RID) const {
    std::lock_guard<std::mutex> lock(m_paramMutex);
    auto it = m_paramDict.find(RID);
    return (it != m_paramDict.end()) ? it->second : -1;
}

void Motor::setTempParam(int RID, double val) {
    std::lock_guard<std::mutex> lock(m_paramMutex);
    m_paramDict[RID] = val;
    if (RID == static_cast<int>(RID::PMAX) || RID == static_cast<int>(RID::VMAX) || RID == static_cast<int>(RID::TMAX))
        evaluateMappingLocked();
}

void Motor::evaluateMappingLocked() {
    auto p = m_paramDict.find(static_cast<int>(RID::PMAX));
    auto v = m_paramDict.find(static_cast<int>(RID::VMAX));
    auto t = m_paramDict.find(static_cast<int>(RID::TMAX));
    if (p == m_paramDict.end() || v == m_paramDict.end() || t == m_paramDict.end()) return;
    const LimitParam limits = MOTOR_LIMIT_PARAMS[static_cast<int>(m_motorType)];
    const bool ok = mappingMatches(limits, p->second, v->second, t->second);
    const uint8_t before = m_mappingCheck.exchange(ok ? 1 : 2, std::memory_order_acq_rel);
    if (!ok && before != 2) {
        SPDLOG_ERROR("Motor[{}] MIT mapping mismatch: registers PMAX {} VMAX {} TMAX {} but the host encodes with {} / {} / {} "
                     "(MOTOR_LIMIT_PARAMS); every command and feedback value would be scaled by the ratio. Fix the motor's "
                     "registers with the Damiao tool (and Save Parameters) before enabling.",
                     m_deviceId, p->second, v->second, t->second, limits.pMax, limits.vMax, limits.tMax);
    } else if (ok && before == 2) {
        SPDLOG_INFO("Motor[{}] MIT mapping now matches ({} / {} / {}).", m_deviceId, p->second, v->second, t->second);
    }
}

std::string Motor::identityString() const {
    std::lock_guard<std::mutex> lock(m_paramMutex);
    auto get = [&](RID rid, const char* fmt) {
        auto it = m_paramDict.find(static_cast<int>(rid));
        if (it == m_paramDict.end()) return std::string("?");
        char buf[32]; std::snprintf(buf, sizeof buf, fmt, it->second); return std::string(buf);
    };
    auto geti = [&](RID rid) {
        auto it = m_paramDict.find(static_cast<int>(rid));
        if (it == m_paramDict.end()) return std::string("?");
        return std::to_string(static_cast<uint32_t>(it->second));
    };
    return "sw_ver " + geti(RID::sw_ver) + " sub_ver " + geti(RID::sub_ver) + " hw_ver " + geti(RID::hw_ver) +
           " NPP " + geti(RID::NPP) + " Gr " + get(RID::Gr, "%.1f") + " KT " + get(RID::KT_Value, "%.4f") +
           " inertia " + get(RID::Inertia, "%.3g") + " PMAX/VMAX/TMAX " + get(RID::PMAX, "%.2f") + "/" +
           get(RID::VMAX, "%.1f") + "/" + get(RID::TMAX, "%.1f") + " OT " + get(RID::OT_Value, "%.0f") +
           " OC " + get(RID::OC_Value, "%.2f") + " timeout " + geti(RID::TIMEOUT) + " mode " + geti(RID::CTRL_MODE) +
           " can_br " + geti(RID::can_br);
}

// State update methods
void Motor::updateState(int status, double q, double dq, double tau, int tmos, int trotor) {
    m_status.store(status, std::memory_order_release);
    m_stateQ.store(q, std::memory_order_release);
    m_stateDq.store(dq, std::memory_order_release);
    m_stateTau.store(tau, std::memory_order_release);
    m_stateTmos.store(tmos, std::memory_order_release);
    m_stateTrotor.store(trotor, std::memory_order_release);
    m_lastUpdateTime.store(mercury::get_monotonic_ns(), std::memory_order_release);
}


// The MIT command packing (setMitControl), this feedback layout and parseMotorParamData are
// mirrored in tools/can_analysis/can_mcap/decoders.py (offline MCAP converter); change both.
StateResult Motor::parseMotorStateData(const std::vector<uint8_t> &data) {
    if (data.size() < 8) {
        return {0, 0, 0, 0, 0, false};
    }

    // Parse state data
    uint8_t status = (data[0] >> 4) & 0x0f; // error status (upper nibble; lower nibble is canId)
    uint16_t q_uint = (static_cast<uint16_t>(data[1]) << 8) | data[2];
    uint16_t dq_uint = (static_cast<uint16_t>(data[3]) << 4) | (static_cast<uint16_t>(data[4]) >> 4);
    uint16_t tau_uint = (static_cast<uint16_t>(data[4] & 0xf) << 8) | data[5];
    int t_mos = static_cast<int>(data[6]);
    int t_rotor = static_cast<int>(data[7]);

    // Convert to physical values
    LimitParam limits = MOTOR_LIMIT_PARAMS[static_cast<int>(m_motorType)];
    double recv_q = utility::uintToDouble(q_uint, -limits.pMax, limits.pMax, 16);
    double recv_dq = utility::uintToDouble(dq_uint, -limits.vMax, limits.vMax, 12);
    double recv_tau = utility::uintToDouble(tau_uint, -limits.tMax, limits.tMax, 12);

    return {status, recv_q, recv_dq, recv_tau, t_mos, t_rotor, true};
}

bool Motor::decodeParamFrame(const uint8_t* data, size_t size, int& rid, double& value) {
    if (size < 8 || !(data[2] == 0x33 || data[2] == 0x55)) return false;
    rid = data[3];
    // uint32 registers per the DM-J8009P-2EC register map: MST_ID..CTRL_MODE (7..10), hw_ver..SN (13..15),
    // NPP (16), can_br and sub_ver (35, 36); everything else is float.
    if ((7 <= rid && rid <= 10) || (13 <= rid && rid <= 16) || (35 <= rid && rid <= 36)) {
        value = utility::uint8sToUint32(data[4], data[5], data[6], data[7]);
    } else {
        std::array<uint8_t, 4> float_bytes = {data[4], data[5], data[6], data[7]};
        value = utility::uint8sToFloat(float_bytes);
    }
    return true;
}

bool Motor::mappingMatches(const LimitParam& table, double pmax, double vmax, double tmax) {
    auto same = [](double a, double b) { return std::fabs(a - b) <= 1e-3 * std::max(1.0, std::fabs(b)); };
    return same(pmax, table.pMax) && same(vmax, table.vMax) && same(tmax, table.tMax);
}

ParamResult Motor::parseMotorParamData(const std::vector<uint8_t> &data) {
    int rid; double num;
    if (!decodeParamFrame(data.data(), data.size(), rid, num)) return {0, NAN, false};
    return {static_cast<uint8_t>(rid), num, true};
}

void Motor::enableMotor() {
    std::lock_guard<std::mutex> txn(m_transactionMutex);
    dataframe_t data(dataframe_enable_motor_t{});
    sendMessage(data, 8, 0, false);
}

void Motor::disableMotor() {
    std::lock_guard<std::mutex> txn(m_transactionMutex);
    dataframe_t data(dataframe_disable_motor_t{});
    sendMessage(data, 8, 0, false);
}

void Motor::setZeroCommand() {
    std::lock_guard<std::mutex> txn(m_transactionMutex);
    dataframe_t data(dataframe_set_zero_position_t{});
    sendMessage(data, 8, 0, false);
}

void Motor::clearMotorError() {
    std::lock_guard<std::mutex> txn(m_transactionMutex);
    dataframe_t data(dataframe_clear_error_t{});
    sendMessage(data, 8, 0, false);
}

void Motor::setMitControl(const MITParam &mit_param) {
    {
        uint64_t t0 = mercury::get_monotonic_ns();
        std::lock_guard<std::mutex> txn(m_transactionMutex);
        uint64_t dt_us = (mercury::get_monotonic_ns() - t0) / 1000ULL;
        if (dt_us > 100) {
            SPDLOG_WARN("Motor[{}]::setMitControl waited {}us for transaction mutex", m_deviceId, dt_us);
        }
        {
            std::lock_guard<std::mutex> lock(m_commandMutex);
            m_lastMitParam = mit_param;
            m_lastSendTimeNs = mercury::get_monotonic_ns();
        }
        uint16_t kp_uint = utility::doubleToUint(mit_param.kp, 0, 500, 12);
        uint16_t kd_uint = utility::doubleToUint(mit_param.kd, 0, 5, 12);

        // Get motor limits based on type
        LimitParam limits = MOTOR_LIMIT_PARAMS[static_cast<int>(m_motorType)];
        uint16_t q_uint = utility::doubleToUint(mit_param.q, -(double) limits.pMax, (double) limits.pMax, 16);
        uint16_t dq_uint = utility::doubleToUint(mit_param.dq, -(double) limits.vMax, (double) limits.vMax, 12);
        uint16_t tau_uint = utility::doubleToUint(mit_param.tau, -(double) limits.tMax, (double) limits.tMax, 12);

        dataframe_t df;
        df.data[0] = static_cast<uint8_t>((q_uint >> 8) & 0xFF);
        df.data[1] = static_cast<uint8_t>(q_uint & 0xFF);
        df.data[2] = static_cast<uint8_t>(dq_uint >> 4);
        df.data[3] = static_cast<uint8_t>(((dq_uint & 0xF) << 4) | ((kp_uint >> 8) & 0xF));
        df.data[4] = static_cast<uint8_t>(kp_uint & 0xFF);
        df.data[5] = static_cast<uint8_t>(kd_uint >> 4);
        df.data[6] = static_cast<uint8_t>(((kd_uint & 0xF) << 4) | ((tau_uint >> 8) & 0xF));
        df.data[7] = static_cast<uint8_t>(tau_uint & 0xFF);
        // Fire-and-forget: motor state feedback arrives asynchronously via
        // CanBus → Motor::callback() → updateState().
        // No prepareWait()/waitResponse() — a 200ms CV wait in a 200Hz
        // (5ms) control loop caused system-wide stalls and emergency stops.
        sendMessage(df, 8, 0, false);
    }
}

void Motor::setPosvelControl(const PosVelParam &posvel_param) {
    std::lock_guard<std::mutex> txn(m_transactionMutex);
    auto pb = utility::floatToUint8s(static_cast<float>(posvel_param.q));
    auto vb = utility::floatToUint8s(static_cast<float>(posvel_param.dq));

    dataframe_t df;
    memcpy(df.data, &pb, sizeof(float));
    memcpy(df.data + 4, &vb, sizeof(float));
    sendMessage(df, 8, 0, false);
}

void Motor::getMotorStatus() {
    std::lock_guard<std::mutex> txn(m_transactionMutex);
    dataframe_t data;
    data.updateMotorStatus.can_id = m_deviceId;
    data.updateMotorStatus.cmd[0] = 0xcc;
    data.updateMotorStatus.cmd[1] = 0;
    sendMessage(data, 8, CMD_API_GET_MOTOR_STATUS, false);
}

void Motor::getRegParam(int RID) {
    uint64_t t0 = mercury::get_monotonic_ns();
    std::lock_guard<std::mutex> txn(m_transactionMutex);
    uint64_t dt_us = (mercury::get_monotonic_ns() - t0) / 1000ULL;
    if (dt_us > 100) {
        SPDLOG_WARN("Motor[{}]::getRegParam waited {}us for transaction mutex", m_deviceId, dt_us);
    }
    dataframe_t data;
    data.registerParam.can_id = m_deviceId;
    data.registerParam.cmd = 0x33;
    data.registerParam.reg_id = RID;
    // Fire-and-forget: response arrives asynchronously via
    // CanBus::dispatch() → Motor::callback() → setTempParam().
    // No prepareWait()/waitResponse() — avoids blocking setMitControl()
    // in the 200 Hz leg thread which shares m_transactionMutex.
    sendMessage(data, 8, CMD_API_GET_MOTOR_PARAMETERS, false);
}

void Motor::writeRegParam(int RID, int val) {
    std::lock_guard<std::mutex> txn(m_transactionMutex);
    dataframe_t data;
    data.registerParam.can_id = m_deviceId;
    data.registerParam.cmd = 0x55;
    data.registerParam.reg_id = RID;
    //data.writeRegisterParam.data=val;
    sendMessage(data, 8, CMD_API_WRITE_MOTOR_PARAMETERS, false);
}

void Motor::saveRegParam(int RID) {
    std::lock_guard<std::mutex> txn(m_transactionMutex);
    dataframe_t data;
    data.registerParam.can_id = m_deviceId;
    data.registerParam.cmd = 0xaa;
    data.registerParam.reg_id = RID;
    sendMessage(data, 8, CMD_API_SAVE_MOTOR_PARAMETERS, false);
}

void Motor::callback(const uint8_t *msg, size_t size) {
    std::vector<uint8_t> data(msg, msg + size);

    // Auto-detect response type from data content
    ParamResult paramResult = parseMotorParamData(data);
    if (paramResult.valid) {
        m_paramsReceived.fetch_add(1, std::memory_order_relaxed);
        setTempParam(paramResult.rid, paramResult.value);
        return;
    }

    StateResult stateResult = parseMotorStateData(data);
    if (stateResult.valid) {
        m_feedbacksReceived.fetch_add(1, std::memory_order_relaxed);
        updateState(stateResult.state, stateResult.position, stateResult.velocity,
                    stateResult.torque, stateResult.t_mos, stateResult.t_rotor);
        return;
    }

    SPDLOG_WARN("Unrecognized message can_id: {}", getRecvId());
}

void Motor::sendMessage(dataframe_t &dataFrame, int len, int command_id, bool reply) {
    m_canHandle->writePacket(dataFrame.data, 8, command_id, reply);
    m_commandsSent.fetch_add(1, std::memory_order_relaxed);
}

LimitParam Motor::getLimitParam(MotorType motor_type) {
    size_t index = static_cast<size_t>(motor_type);
    if (index >= MOTOR_LIMIT_PARAMS.size()) {
        throw std::invalid_argument("Invalid motor type: " + std::to_string(static_cast<int>(motor_type)));
    }
    return MOTOR_LIMIT_PARAMS[index];
}
