#pragma once

#include <array>
#include <map>
#include <cstdint>
#include <string>
#include <vector>

/**
 * Singleton that loads config/config.yaml and exposes every value that was
 * previously hard-coded across the project.
 *
 * Call Config::instance() to obtain the (lazily-initialised) singleton.
 * On the first call it reads config.yaml from the path given by init(),
 * or falls back to "../config/config.yaml".
 */
class Config {
public:
    // --- MQTT -----------------------------------------------------------------
    struct Mqtt {
        std::string mode;
        std::string clientId;
        std::string username;
        std::string password;
        std::string address;
        std::string broker;
        std::string host;
        std::string port;
        std::string mqttPort;
        int inPort = 0;
        int outPort = 0;
        int qos = 0;
        int robotId = 1;
        std::vector<std::string> topics;
    };

    // --- UDP ------------------------------------------------------------------
    struct Udp {
        std::string serverIp;
        int baseLocalPort = 0;
        int baseRemotePort = 0;
        std::string clientIpLeft;
        std::string clientIpRight;
    };

    // --- CAN transport ---------------------------------------------------------
    struct CanBusCfg {
        int id = 0;                 // bus number; legs pick a bus by motor.legs[].server_id
        std::string interface;      // SocketCAN interface name (phase 2), e.g. "can0"
        std::string transport;      // optional per-bus override of Can::transport
        bool fd = false;            // CAN FD link (1 Mbit/s arbitration, 5 Mbit/s data), 8-byte payloads
    };

    struct Can {
        std::string transport = "udp";  // udp | socketcan
        std::vector<CanBusCfg> buses;
        bool rxFilter = true;           // CAN_RAW_FILTER on device reply IDs + 0x7FF (phase 2)
    };

    enum class ImuType { INT,
                         FLOAT };
    // --- UDP ------------------------------------------------------------------
    struct Imu {
        std::string transport = "udp";   // udp (E810 bridge) or socketcan (shared leg channel)
        std::string interface = "can0";  // SocketCAN interface when transport is socketcan
        std::string serverIp;            // UDP: local address to bind
        int localPort = 0;               // UDP: local port the bridge sends to
        ImuType type = ImuType::FLOAT;
        int baseId = 0x515;              // first CAN ID of the sequence
        int numFrames = 3;               // frames per measurement cycle
        double rateHz = 500.0;           // measurement cycle rate (LPMS-IG1 at 500 Hz, alone on can1)
        // Sign convention of the device's acceleration channels. "gravity_vector": the device reports
        // the gravity direction in the body frame (LPMS-IG1 calibrated accelerometer, z = -1 g when
        // upright, bench 2026-12-26) and the reader negates it; "specific_force": passed on unchanged.
        // Staged imu_acc is always specific force in g, +1 on z when upright.
        std::string accConvention = "gravity_vector";
    };

    // --- Motor / Leg ----------------------------------------------------------
    struct MotorType {
        std::string name;
        int id = 0;
        double positionMax = 0;
        double velocityMax = 0;
        double torqueMax = 0;
    };

    struct Leg {
        std::string name;
        int baseId = 0;
        int serverId = 0;
        std::string motorType;
        std::vector<int> deviceIds;
    };

    struct Motor {
        std::string observerIp;
        int motorsPerLeg = 0;
        std::vector<MotorType> types;
        std::vector<Leg> legs;
        bool requireMappingCheck = true;   // hold MIT dispatch until PMAX/VMAX/TMAX are read back (tech_debt 5.4)
    };
    struct Logger {
        std::string path;
        std::string level;
        int maxSize = 0;
        int rotation = 3;
    };

    // --- Control -------------------------------------------------------------
    struct Control {
        int legHz = 400;               // leg control tick rate; both legs step once per tick
        bool wakeController = true;    // tick frame hook (after both legs publish, before they dispatch) wakes the controller waiting on the header's tick counter
        uint64_t legPeriodNs() const { return 1'000'000'000ULL / static_cast<uint64_t>(legHz); }
    };
    // --- Scheduling (CAN-over-SPI plan, section 6) -----------------------------
    struct ThreadSched {
        std::string policy = "other";  // fifo | rr | other
        int priority = 0;
        int nice = 0;
        std::vector<int> cpus;         // empty = no affinity change
    };

    struct Scheduling {
        bool enabled = true;
        bool lockMemory = true;        // mlockall in the robot process
        int irqCpu = 3;                // where can-rt-tune.service routes mcp251xfd/SPI IRQs
        std::map<std::string, ThreadSched> threads;  // keyed by thread name
    };

    // --- Driver Station -------------------------------------------------------
    struct DriverStation {
        int udpPort = 61123;
        std::map<std::string, std::string> buttons;
    };

    // --- Access ---------------------------------------------------------------
    static Config &instance();
    static void init(const std::string &yamlPath);

    const Mqtt &mqtt() const { return m_mqtt; }
    const Udp &udp() const { return m_udp; }
    Udp &udp() { return m_udp; }  // tools override the bridge addresses from the command line
    const Can &can() const { return m_can; }
    const Imu &imu() const { return m_imu; }
    const Motor &motor() const { return m_motor; }
    const Logger &logger() const { return m_logger; }
    const DriverStation &driverStation() const { return m_driverStation; }
    const Scheduling &scheduling() const { return m_scheduling; }
    const Control &control() const { return m_control; }
    /** Bus number of the leg that owns `deviceId`, or -1 when no leg lists it. */
    int busForDevice(int deviceId) const;
    /** Device ids of every motor whose leg names `busId` as its server_id. */
    std::vector<int> devicesOnBus(int busId) const;
    /** Distinct bus numbers named by the legs, ascending. */
    std::vector<int> motorBuses() const;
    /** The can.buses entry for `busId`, or nullptr. */
    const CanBusCfg *findBus(int busId) const;

    /** Find a motor-type descriptor by name (e.g. "DM8009"). */
    const MotorType *findMotorType(const std::string &name) const;

    /** Find a leg descriptor by name (e.g. "left" or "right"). */
    const Leg *findLeg(const std::string &name) const;

private:
    Config() = default;
    void load(const std::string &yamlPath);

    Mqtt m_mqtt;
    Udp m_udp;
    Can m_can;
    Imu m_imu;
    Motor m_motor;
    Logger m_logger;
    DriverStation m_driverStation;
    Scheduling m_scheduling;
    Control m_control;

    static std::string s_yamlPath;
};
