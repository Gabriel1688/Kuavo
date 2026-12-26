#pragma once

#include "CAN.h"
#include "Common.h"
#include "DmFrame.h"
#include <atomic>
#include <cstdint>
#include <cstring>
#include <map>
#include <memory>
#include <mutex>
#include <vector>


static_assert(std::atomic<double>::is_always_lock_free,
              "std::atomic<double> must be lock-free for real-time use");

//MIT_MODE = 0x000
class Motor {
public:
    // Constructor
    Motor(MotorType motor_type, uint32_t device_id);

    // State getters
    /*
     * @brief get motor position
     * @return motor position
     */
    double getPosition() const {
        return m_stateQ.load(std::memory_order_acquire);
    }

    /*
     * @brief get motor Velocity
     * @return motor Velocity
     */
    double getVelocity() const {
        return m_stateDq.load(std::memory_order_acquire);
    }

    /*
     * @brief get motor torque
     * @return motor torque
     */
    double getTorque() const {
        return m_stateTau.load(std::memory_order_acquire);
    }
    int getStateTmos() const {
        return m_stateTmos.load(std::memory_order_acquire);
    }
    int getStateTrotor() const {
        return m_stateTrotor.load(std::memory_order_acquire);
    }

    // Motor property getters
    uint32_t getSendId() const { return m_deviceId; }
    uint32_t getRecvId() const { return m_deviceId + 0x10; }
    MotorType getMotorType() const { return m_motorType; }

    int getState() const {
        return m_status.load(std::memory_order_acquire);
    }

    MITParam getLastMitParam() const {
        std::lock_guard<std::mutex> lock(m_commandMutex);
        return m_lastMitParam;
    }

    uint64_t getCommandsSent() const { return m_commandsSent.load(std::memory_order_relaxed); }
    uint64_t getFeedbacksReceived() const { return m_feedbacksReceived.load(std::memory_order_relaxed); }
    uint64_t getParamsReceived() const { return m_paramsReceived.load(std::memory_order_relaxed); }

    uint64_t getLastUpdateTime() const {
        return m_lastUpdateTime.load(std::memory_order_acquire);
    }

    // Enable status getters
    bool isEnabled() const { return m_enabled.load(); }

    // Parameter methods. getParam returns the last value read back for RID, -1 when never read.
    double getParam(int RID) const;

    // Mapping read-back (Controller_Bip tech_debt 5.4, 7e.3): the MIT frame is encoded with
    // MOTOR_LIMIT_PARAMS, which must equal the motor's PMAX/VMAX/TMAX registers (0x15..0x17) or
    // every command and feedback value is scaled by the ratio. Evaluated when the three registers
    // have been read back (Robot::robotPeriodic sweeps IDENTITY_REGISTERS at 10 Hz).
    enum class MappingCheck : uint8_t { UNKNOWN = 0, OK = 1, MISMATCH = 2 };
    // Pure helpers, also used by tools/test_mapping_check.cpp: decode a 0x33/0x55 register reply (float or
    // uint32 by register id, as the manual's register map types them) and compare the three mapping ranges.
    static bool decodeParamFrame(const uint8_t* data, size_t size, int& rid, double& value);
    static bool mappingMatches(const LimitParam& table, double pmax, double vmax, double tmax);
    MappingCheck mappingCheck() const { return static_cast<MappingCheck>(m_mappingCheck.load(std::memory_order_acquire)); }
    // One line with the registers that identify the unit: firmware, pole pairs, gear ratio, KT,
    // rotor inertia and the three mapping ranges. Empty entries read "?" until swept.
    std::string identityString() const;
    // Registers the sweep reads, mapping ranges first so the check completes early.
    static constexpr int IDENTITY_REGISTERS[] = {21, 22, 23, 14, 36, 13, 16, 20, 1, 12, 2, 3, 9, 10, 35};
    static constexpr size_t IDENTITY_REGISTER_COUNT = sizeof(IDENTITY_REGISTERS) / sizeof(IDENTITY_REGISTERS[0]);

    // Static methods for motor properties
    static LimitParam getLimitParam(MotorType motor_type);

    // CAN Commands
    void enableMotor();
    void disableMotor();
    void setZeroCommand();
    void clearMotorError();
    void getMotorStatus();
    void getRegParam(int RID);
    void writeRegParam(int RID, int val);
    void saveRegParam(int RID);

    //Only support the MIT control mode.
    void setMitControl(const MITParam &mit_param);
    void setPosvelControl(const PosVelParam &posvel_param);

    void callback(const uint8_t *msg, size_t size);

    // Static trampoline for function-pointer-based callback dispatch.
    // Avoids std::function/std::bind overhead in the hot packet path.
    static void packetTrampoline(void* ctx, const uint8_t* data, size_t len) {
        static_cast<Motor*>(ctx)->callback(data, len);
    }

    // State update methods
    void updateState(int status, double q, double dq, double tau, int tmos, int trotor);
    void setEnabled(bool enabled);
    void setTempParam(int RID, double val);
    void setStateTmos(int tmos) {
        m_stateTmos.store(tmos, std::memory_order_release);
    }
    void setStateTrotor(int trotor) {
        m_stateTrotor.store(trotor, std::memory_order_release);
    }

private:
    void sendMessage(dataframe_t &dataFrame, int len = 8, int command_id = 0, bool reply = false);
    StateResult parseMotorStateData(const std::vector<uint8_t> &data);
    ParamResult parseMotorParamData(const std::vector<uint8_t> &data);

    // Motor identifiers
    uint32_t m_deviceId;
    MotorType m_motorType;

    // Enable status
    std::atomic<bool> m_enabled{false};
    std::atomic<int> m_status;

    // Current state
    std::atomic<double> m_stateQ, m_stateDq, m_stateTau;
    std::atomic<int> m_stateTmos, m_stateTrotor;
    MITParam m_lastMitParam{};
    uint64_t m_lastSendTimeNs{};  // CLOCK_MONOTONIC nanoseconds
    std::atomic<uint64_t> m_lastUpdateTime{};
    std::atomic<uint64_t> m_commandsSent{0};       // frames handed to the CAN layer
    std::atomic<uint64_t> m_feedbacksReceived{0};  // state feedback frames parsed
    std::atomic<uint64_t> m_paramsReceived{0};     // register read/write responses parsed

    // Motor feedback parameters  --reserved.
    // https://github.com/dmBots/motor-control-routine/blob/9137a5bdacc295ccd165ef6e7d06e649a517d096/
    // stm32%E4%BE%8B%E7%A8%8B/dm_ctrl(DM3519%20%E4%B8%80%E6%8B%96%E5%9B%9B)/User/dm_motor_drv.h#L177
    motor_ctrl_t m_motorCtrl;

    // Parameter storage (register id -> last value read back)
    std::map<int, double> m_paramDict;
    mutable std::mutex m_paramMutex;
    std::atomic<uint8_t> m_mappingCheck{0};   // MappingCheck
    void evaluateMappingLocked();             // m_paramMutex held
    mutable std::mutex m_commandMutex;

    std::mutex m_transactionMutex;  // serializes commands per motor


    std::shared_ptr<CAN> m_canHandle;
    client_observer_t<uint8_t> m_observer;
};
