#include "Config.h"
#include <algorithm>

#include <yaml-cpp/yaml.h>

#include <stdexcept>

#include "spdlog/spdlog.h"


// ---------- static state -----------------------------------------------------
std::string Config::s_yamlPath;

void Config::init(const std::string &yamlPath) {
    s_yamlPath = yamlPath;
}

Config &Config::instance() {
    static Config cfg;
    static bool loaded = false;
    if (!loaded) {
        std::string path = s_yamlPath.empty() ? "../config/config.yaml" : s_yamlPath;
        cfg.load(path);
        loaded = true;
    }
    return cfg;
}

// ---------- load -------------------------------------------------------------
void Config::load(const std::string &yamlPath) {
    YAML::Node root;
    try {
        root = YAML::LoadFile(yamlPath);
    } catch (const std::exception &e) {
        throw std::runtime_error("Config: cannot open " + yamlPath + " : " + e.what());
    }

    // ---- MQTT ----------------------------------------------------------------
    if (root["mqtt"]) {
        auto mq = root["mqtt"];
        if (mq["mode"])
            m_mqtt.mode = mq["mode"].as<std::string>();
        if (mq["client_id"])
            m_mqtt.clientId = mq["client_id"].as<std::string>();
        if (mq["username"])
            m_mqtt.username = mq["username"].as<std::string>();
        if (mq["password"])
            m_mqtt.password = mq["password"].as<std::string>();
        if (mq["address"])
            m_mqtt.address = mq["address"].as<std::string>();
        if (mq["mqtt_broker"])
            m_mqtt.broker = mq["mqtt_broker"].as<std::string>();
        if (mq["host"])
            m_mqtt.host = mq["host"].as<std::string>();
        if (mq["port"])
            m_mqtt.port = mq["port"].as<std::string>();
        if (mq["mqtt_port"])
            m_mqtt.mqttPort = mq["mqtt_port"].as<std::string>();
        if (mq["in_port"])
            m_mqtt.inPort = mq["in_port"].as<int>();
        if (mq["out_port"])
            m_mqtt.outPort = mq["out_port"].as<int>();
        if (mq["qos"])
            m_mqtt.qos = mq["qos"].as<int>();
        if (mq["robot_id"])
            m_mqtt.robotId = mq["robot_id"].as<int>();
        if (mq["topics"]) {
            for (auto it = mq["topics"].begin(); it != mq["topics"].end(); ++it) {
                m_mqtt.topics.push_back(it->as<std::string>());
            }
        }
    }

    // ---- UDP -----------------------------------------------------------------
    if (root["udp"]) {
        auto ud = root["udp"];
        if (ud["server_ip"])
            m_udp.serverIp = ud["server_ip"].as<std::string>();
        if (ud["base_local_port"])
            m_udp.baseLocalPort = ud["base_local_port"].as<int>();
        if (ud["base_remote_port"])
            m_udp.baseRemotePort = ud["base_remote_port"].as<int>();
        if (ud["client_ip"]) {
            auto ci = ud["client_ip"];
            if (ci["left"])
                m_udp.clientIpLeft = ci["left"].as<std::string>();
            if (ci["right"])
                m_udp.clientIpRight = ci["right"].as<std::string>();
        }
    }
    // ---- CAN transport -------------------------------------------------------
    if (root["can"]) {
        auto can = root["can"];
        if (can["transport"])
            m_can.transport = can["transport"].as<std::string>();
        if (can["rx_filter"])
            m_can.rxFilter = can["rx_filter"].as<bool>();
        if (can["buses"]) {
            for (auto it = can["buses"].begin(); it != can["buses"].end(); ++it) {
                CanBusCfg bus;
                auto node = *it;
                if (node["id"])
                    bus.id = node["id"].as<int>();
                if (node["interface"])
                    bus.interface = node["interface"].as<std::string>();
                if (node["transport"])
                    bus.transport = node["transport"].as<std::string>();
                if (node["fd"])
                    bus.fd = node["fd"].as<bool>();
                m_can.buses.push_back(bus);
            }
        }
    }
    // ---- IMU -----------------------------------------------------------------
    if (root["imu"]) {
        auto imu = root["imu"];
        if (imu["server_ip"])
            m_imu.serverIp = imu["server_ip"].as<std::string>();
        if (imu["local_port"])
            m_imu.localPort = imu["local_port"].as<int>();
        if (imu["value_mode"]) {
            m_imu.type = (imu["value_mode"].as<std::string>() == "float" ? ImuType::FLOAT : ImuType::INT);
        }
        if (imu["base_id"])
            m_imu.baseId = imu["base_id"].as<int>();
        if (imu["num_frames"])
            m_imu.numFrames = imu["num_frames"].as<int>();
        if (imu["rate_hz"])
            m_imu.rateHz = imu["rate_hz"].as<double>();
        if (imu["transport"])
            m_imu.transport = imu["transport"].as<std::string>();
        if (imu["interface"])
            m_imu.interface = imu["interface"].as<std::string>();
        if (imu["acc_convention"])
            m_imu.accConvention = imu["acc_convention"].as<std::string>();
    }
    // ---- Motor ---------------------------------------------------------------
    if (root["motor"]) {
        auto mo = root["motor"];
        if (mo["observer_ip"])
            m_motor.observerIp = mo["observer_ip"].as<std::string>();
        if (mo["motors_per_leg"])
            m_motor.motorsPerLeg = mo["motors_per_leg"].as<int>();
        if (mo["require_mapping_check"])
            m_motor.requireMappingCheck = mo["require_mapping_check"].as<bool>();

        // motor types
        if (mo["types"]) {
            for (auto it = mo["types"].begin(); it != mo["types"].end(); ++it) {
                MotorType mt;
                mt.name = it->first.as<std::string>();
                auto child = it->second;
                if (child["id"])
                    mt.id = child["id"].as<int>();
                if (child["position_max"])
                    mt.positionMax = child["position_max"].as<double>();
                if (child["velocity_max"])
                    mt.velocityMax = child["velocity_max"].as<double>();
                if (child["torque_max"])
                    mt.torqueMax = child["torque_max"].as<double>();
                m_motor.types.push_back(mt);
            }
        }

        // legs
        if (mo["legs"]) {
            for (auto it = mo["legs"].begin(); it != mo["legs"].end(); ++it) {
                Leg leg;
                leg.name = it->first.as<std::string>();
                auto child = it->second;
                if (child["base_id"])
                    leg.baseId = child["base_id"].as<int>();
                if (child["server_id"])
                    leg.serverId = child["server_id"].as<int>();
                if (child["motor_type"])
                    leg.motorType = child["motor_type"].as<std::string>();
                if (child["device_ids"]) {
                    for (auto jt = child["device_ids"].begin(); jt != child["device_ids"].end(); ++jt) {
                        leg.deviceIds.push_back(jt->as<int>());
                    }
                }
                m_motor.legs.push_back(leg);
            }
        }
        // ---- Logger -----------------------------------------------------------------
        if (root["logger"]) {
            auto logger = root["logger"];
            if (logger["path"])
                m_logger.path = logger["path"].as<std::string>();
            if (logger["level"])
                m_logger.level = logger["level"].as<std::string>();
            if (logger["maxSize"]) {
                m_logger.maxSize = logger["maxSize"].as<int>();
            }
            if (logger["rotation"])
                m_logger.rotation = logger["rotation"].as<int>();
        }
    }

    // ---- Control ---------------------------------------------------------------
    if (root["control"]) {
        auto ctl = root["control"];
        if (ctl["leg_hz"]) {
            m_control.legHz = ctl["leg_hz"].as<int>();
            if (m_control.legHz < 100 || m_control.legHz > 1000) {
                throw std::runtime_error("Config: control.leg_hz = " + std::to_string(m_control.legHz) +
                                         " is outside the accepted range 100..1000");
            }
        }
        if (ctl["wake_controller"])
            m_control.wakeController = ctl["wake_controller"].as<bool>();
    }

    // ---- Scheduling ----------------------------------------------------------
    if (root["scheduling"]) {
        auto sc = root["scheduling"];
        if (sc["enabled"])
            m_scheduling.enabled = sc["enabled"].as<bool>();
        if (sc["lock_memory"])
            m_scheduling.lockMemory = sc["lock_memory"].as<bool>();
        if (sc["irq_cpu"])
            m_scheduling.irqCpu = sc["irq_cpu"].as<int>();
        if (sc["threads"]) {
            for (auto it = sc["threads"].begin(); it != sc["threads"].end(); ++it) {
                ThreadSched ts;
                auto t = it->second;
                if (t["policy"])
                    ts.policy = t["policy"].as<std::string>();
                if (t["priority"])
                    ts.priority = t["priority"].as<int>();
                if (t["nice"])
                    ts.nice = t["nice"].as<int>();
                if (t["cpu"]) {
                    if (t["cpu"].IsSequence()) {
                        for (auto c = t["cpu"].begin(); c != t["cpu"].end(); ++c)
                            ts.cpus.push_back(c->as<int>());
                    } else {
                        ts.cpus.push_back(t["cpu"].as<int>());
                    }
                }
                m_scheduling.threads[it->first.as<std::string>()] = ts;
            }
        }
    }

    // ---- Driver Station ---------------------------------------------------------
    if (root["driver_station"]) {
        auto ds = root["driver_station"];
        if (ds["udp_port"])
            m_driverStation.udpPort = ds["udp_port"].as<int>();
        if (ds["buttons"]) {
            auto buttons = ds["buttons"];
            for (auto it = buttons.begin(); it != buttons.end(); ++it) {
                m_driverStation.buttons[it->first.as<std::string>()] = it->second.as<std::string>();
            }
        }
    }

    SPDLOG_INFO("Config loaded from {}", yamlPath);
}

// ---------- finders ----------------------------------------------------------
const Config::MotorType *Config::findMotorType(const std::string &name) const {
    for (auto &mt : m_motor.types) {
        if (mt.name == name)
            return &mt;
    }
    return nullptr;
}

const Config::Leg *Config::findLeg(const std::string &name) const {
    for (auto &l : m_motor.legs) {
        if (l.name == name)
            return &l;
    }
    return nullptr;
}

int Config::busForDevice(int deviceId) const {
    for (const auto &leg : m_motor.legs) {
        for (int d : leg.deviceIds) {
            if (d == deviceId) return leg.serverId;
        }
    }
    return -1;
}

std::vector<int> Config::devicesOnBus(int busId) const {
    std::vector<int> out;
    for (const auto &leg : m_motor.legs) {
        if (leg.serverId != busId) continue;
        out.insert(out.end(), leg.deviceIds.begin(), leg.deviceIds.end());
    }
    return out;
}

std::vector<int> Config::motorBuses() const {
    std::vector<int> out;
    for (const auto &leg : m_motor.legs) {
        if (std::find(out.begin(), out.end(), leg.serverId) == out.end()) out.push_back(leg.serverId);
    }
    std::sort(out.begin(), out.end());
    return out;
}

const Config::CanBusCfg *Config::findBus(int busId) const {
    for (const auto &bus : m_can.buses) {
        if (bus.id == busId) return &bus;
    }
    return nullptr;
}
