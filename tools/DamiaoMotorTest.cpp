/**
 * @file DamiaoMotorTest.cpp
 * @brief Active test client for Damiao motor controllers.
 *
 * Two modes:
 *   direct - send raw CAN frames through CanBus::sendMsg() (no Motor/CAN)
 *   stack  - use the Motor class API (Motor -> CAN -> CANAPI -> CanBus)
 *
 * Defaults to DM8009 limits. Run against DamiaoSimulator first, then use
 * --allow-motion and --allow-write with real hardware.
 */

#include "damiao_frame_utils.h"
#include "common/Config.h"
#include "mercury_shm.h"
#include "motor/CAN.h"
#include "motor/Motor.h"
#include "motor/CanBus.h"
#include "spdlog/spdlog.h"

#include <atomic>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <pthread.h>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

using namespace std::chrono_literals;

namespace hal::init {
void InitializeCANAPI(int instanceId);
}

static std::atomic<bool> g_running{true};

class DamiaoMotorTest;
static std::atomic<DamiaoMotorTest*> g_app{nullptr};

// ============================================================================
// Options and CLI parsing
// ============================================================================

struct Options {
    enum Mode { Direct, Stack };
    Mode mode = Direct;
    std::vector<uint16_t> motorIds;
    std::string configPath;
    std::string remoteIp;
    int localPort = 0;
    int remotePort = 0;
    std::string scriptPath;
    bool report = false;
    bool allowMotion = false;
    bool allowWrite = false;
    damiao::LimitParam limits{12.5, 45.0, 54.0};  // DM8009 default
};

static std::vector<std::string> split(const std::string& s, char delim) {
    std::vector<std::string> tokens;
    std::string token;
    std::stringstream ss(s);
    while (std::getline(ss, token, delim)) {
        if (!token.empty()) tokens.push_back(token);
    }
    return tokens;
}

static std::string trim(const std::string& s) {
    size_t start = s.find_first_not_of(" \t\r\n");
    if (start == std::string::npos) return "";
    size_t end = s.find_last_not_of(" \t\r\n");
    return s.substr(start, end - start + 1);
}

static bool parseInt(const std::string& s, int& out) {
    try {
        size_t pos;
        out = std::stoi(s, &pos);
        return pos == s.size();
    } catch (...) {
        return false;
    }
}

static bool parseDouble(const std::string& s, double& out) {
    try {
        size_t pos;
        out = std::stod(s, &pos);
        return pos == s.size();
    } catch (...) {
        return false;
    }
}

static bool parseMotorIdList(const std::string& s, std::vector<uint16_t>& out) {
    for (const auto& tok : split(s, ',')) {
        try {
            int id = std::stoi(tok, nullptr, 0);
            if (id <= 0 || id > 127) {
                std::cerr << "Invalid motor id: " << tok << "\n";
                return false;
            }
            out.push_back(static_cast<uint16_t>(id));
        } catch (...) {
            std::cerr << "Invalid motor id: " << tok << "\n";
            return false;
        }
    }
    return !out.empty();
}

static bool parseLimits(const std::string& s, damiao::LimitParam& out) {
    auto parts = split(s, ',');
    if (parts.size() != 3) return false;
    return parseDouble(parts[0], out.pMax) &&
           parseDouble(parts[1], out.vMax) &&
           parseDouble(parts[2], out.tMax);
}

static std::string normalizeFlag(const std::string& s) {
    if (s.size() > 2 && s[0] == '-' && s[1] == '-') return s.substr(2);
    if (s.size() > 1 && s[0] == '-') return s.substr(1);
    return s;
}

static bool parseArgs(int argc, char* argv[], Options& opts) {
    int i = 1;
    if (i >= argc) return false;

    std::string sub = argv[i++];
    if (sub == "direct") opts.mode = Options::Direct;
    else if (sub == "stack") opts.mode = Options::Stack;
    else return false;

    for (; i < argc; ++i) {
        std::string arg = argv[i];
        std::string opt = normalizeFlag(arg);
        auto need = [&](const char* /*opt_name*/) -> std::string {
            if (i + 1 >= argc) {
                std::cerr << "Missing value for " << arg << "\n";
                return "";
            }
            return std::string(argv[++i]);
        };

        if (opt == "ids") {
            if (!parseMotorIdList(need("ids"), opts.motorIds)) return false;
        } else if (opt == "config") {
            opts.configPath = need("config");
        } else if (opt == "remote-ip") {
            opts.remoteIp = need("remote-ip");
        } else if (opt == "local-port") {
            int p;
            if (!parseInt(need("local-port"), p) || p <= 0 || p > 65535) return false;
            opts.localPort = p;
        } else if (opt == "remote-port") {
            int p;
            if (!parseInt(need("remote-port"), p) || p <= 0 || p > 65535) return false;
            opts.remotePort = p;
        } else if (opt == "script") {
            opts.scriptPath = need("script");
        } else if (opt == "report") {
            opts.report = true;
        } else if (opt == "allow-motion") {
            opts.allowMotion = true;
        } else if (opt == "allow-write") {
            opts.allowWrite = true;
        } else if (opt == "limits") {
            if (!parseLimits(need("limits"), opts.limits)) return false;
        } else if (opt == "h" || opt == "help") {
            return false;
        } else {
            std::cerr << "Unknown option: " << arg << "\n";
            return false;
        }
    }

    if (opts.motorIds.empty()) {
        std::cerr << "No motor ids provided. Use --ids 1,2,3\n";
        return false;
    }
    return true;
}

static void printUsage(const char* prog) {
    std::cout << "Usage:\n"
              << "  " << prog << " direct|stack [options]\n\n"
              << "Options (single or double leading dash is accepted):\n"
              << "  --ids ID,ID,...          Motor IDs to test (required)\n"
              << "  --config PATH            Config YAML (default: ../config/config.yaml)\n"
              << "  --remote-ip IP           Override remote/client IP for both legs\n"
              << "  --local-port PORT        Override UDP base local port\n"
              << "  --remote-port PORT       Override UDP base remote port\n"
              << "  --limits p,v,t           Motor limits (default 12.5,45,54 for DM8009)\n"
              << "  --script FILE            Run commands from file and exit\n"
              << "  --report                 Print report at end of script\n"
              << "  --allow-motion           Enable mit/posvel/vel/posforce commands\n"
              << "  --allow-write            Enable parameter write commands\n"
              << "\n"
              << "Interactive commands:\n"
              << "  enable <id>              Send enable command\n"
              << "  disable <id>             Send disable command\n"
              << "  save <id>                Save zero position\n"
              << "  clear <id>               Clear motor error\n"
              << "  mit <id> q=... v=... t=... kp=... kd=...\n"
              << "  posvel <id> q=... v=...\n"
              << "  vel <id> v=...\n"
              << "  posforce <id> q=... vlim=... ilim=...\n"
              << "  get <id> <RID>           Read parameter\n"
              << "  write <id> <RID> <value> Write parameter\n"
              << "  status <id>              Show latest motor state\n"
              << "  report                   Print timing report\n"
              << "  help                     Show this help\n"
              << "  quit                     Exit\n";
}

// ============================================================================
// Timing
// ============================================================================

struct LatencyStats {
    uint64_t count = 0;
    uint64_t total_us = 0;
    uint64_t min_us = UINT64_MAX;
    uint64_t max_us = 0;
    void add(uint64_t latency_us) {
        if (latency_us == 0) return;
        ++count;
        total_us += latency_us;
        if (latency_us < min_us) min_us = latency_us;
        if (latency_us > max_us) max_us = latency_us;
    }
    double avg() const { return count ? static_cast<double>(total_us) / count : 0.0; }
};

// ============================================================================
// Direct-mode motor state
// ============================================================================

struct DirectMotorState;

struct DirectMotorState {
    uint16_t id = 0;
    int serverId = 0;
    bool enabled = false;
    uint64_t commandsSent = 0;
    uint64_t feedbacksReceived = 0;
    uint64_t lastSendNs = 0;
    std::string lastCommandType;
    damiao::LimitParam limits{};
    DamiaoMotorTest* app = nullptr;
    damiao::Feedback lastFeedback{};
    damiao::ParamResult lastParam{};
    bool hasParam = false;
    std::mutex mutex;

    static void onPacket(void* ctx, const uint8_t* data, size_t /*size*/) {
        static_cast<DirectMotorState*>(ctx)->handlePacket(data);
    }

    void handlePacket(const uint8_t* data);
};

// ============================================================================
// Main test class
// ============================================================================

class DamiaoMotorTest {
public:
    ~DamiaoMotorTest() { cleanup(); }

    bool init(const Options& opts);
    void run();
    void cleanup();
    void recordLatency(const std::string& cmd, uint64_t latency_us);
    const damiao::LimitParam& limits() const { return opts_.limits; }

private:
    Options opts_;
    std::vector<uint16_t> motorIds_;
    std::map<uint16_t, std::unique_ptr<DirectMotorState>> directStates_;
    std::vector<std::shared_ptr<Motor>> stackMotors_;
    std::map<uint16_t, std::shared_ptr<Motor>> stackMotorById_;
    std::map<uint16_t, uint64_t> stackExtraSent_;

    std::map<std::string, LatencyStats> latencyStats_;
    std::mutex latencyMutex_;

    bool initConfig();
    bool initDirect();
    bool initStack();
    void runInteractive();
    void runScript();
    bool executeCommand(const std::string& line);

    bool sendDirectCommand(uint16_t id, const std::array<uint8_t, 8>& data,
                           uint16_t canId, const std::string& cmdType);
    bool directWaitResponse(uint16_t id, uint64_t timeoutMs);

    bool stackSendEnable(uint16_t id, bool enable);
    bool stackSendMit(uint16_t id, const std::map<std::string, double>& args);
    bool stackSendPosVel(uint16_t id, const std::map<std::string, double>& args);
    bool stackSendVelocity(uint16_t id, double v);
    bool stackSendPosForce(uint16_t id, const std::map<std::string, double>& args);
    bool stackGetParam(uint16_t id, uint8_t rid);
    bool stackWriteParam(uint16_t id, uint8_t rid, double value);
    bool stackWaitFeedback(uint16_t id, uint64_t timeoutMs, const std::string& cmdType);
    bool sendStackUdpCommand(uint16_t id, const std::array<uint8_t, 8>& data,
                           uint16_t canId, const std::string& cmdType);

    int serverIdForMotor(uint16_t id) const;
    bool isRemoteReal() const;
    void printMotorStatus(uint16_t id, std::ostream& os);
    void printReport();
};

void DirectMotorState::handlePacket(const uint8_t* data) {
    std::lock_guard<std::mutex> lock(mutex);
    if (lastCommandType == "get" || lastCommandType == "write") {
        lastParam = damiao::unpack_param_response(data);
        hasParam = true;
    } else {
        lastFeedback = damiao::unpack_feedback(data, limits);
        enabled = (lastFeedback.status == 0x01);
    }
    ++feedbacksReceived;
    if (lastSendNs > 0 && app) {
        uint64_t latency = (mercury::get_monotonic_ns() - lastSendNs) / 1000ULL;
        app->recordLatency(lastCommandType, latency);
    }
}

void DamiaoMotorTest::recordLatency(const std::string& cmd, uint64_t latency_us) {
    if (cmd.empty() || latency_us == 0) return;
    std::lock_guard<std::mutex> lock(latencyMutex_);
    latencyStats_[cmd].add(latency_us);
}

int DamiaoMotorTest::serverIdForMotor(uint16_t id) const {
    const int maxCanDevice = Config::instance().motor().maxCanDevice;
    return (id < maxCanDevice) ? 0 : 1;
}

bool DamiaoMotorTest::isRemoteReal() const {
    const auto& cfg = Config::instance().udp();
    auto notLoopback = [](const std::string& ip) {
        return ip != "127.0.0.1" && ip != "localhost" && ip != "::1";
    };
    return notLoopback(cfg.clientIpLeft) || notLoopback(cfg.clientIpRight);
}

bool DamiaoMotorTest::initConfig() {
    std::string path = opts_.configPath;
    if (path.empty()) {
        if (std::ifstream("config/config.yaml").good()) {
            path = "config/config.yaml";
        } else if (std::ifstream("../config/config.yaml").good()) {
            path = "../config/config.yaml";
        } else if (std::ifstream("../../config/config.yaml").good()) {
            path = "../../config/config.yaml";
        } else {
            std::cerr << "Could not find config.yaml; use --config PATH\n";
            return false;
        }
    }
    Config::init(path);

    // Force Config to load so we can override UDP fields.
    auto& cfgUdp = Config::instance().udp();
    if (!opts_.remoteIp.empty()) {
        cfgUdp.clientIpLeft = opts_.remoteIp;
        cfgUdp.clientIpRight = opts_.remoteIp;
    }
    if (opts_.localPort > 0) cfgUdp.baseLocalPort = opts_.localPort;
    if (opts_.remotePort > 0) cfgUdp.baseRemotePort = opts_.remotePort;

    if ((opts_.allowMotion || opts_.allowWrite) && isRemoteReal()) {
        std::cerr << "WARNING: --allow-motion/--allow-write active against non-loopback remote IP.\n";
    }
    return true;
}

bool DamiaoMotorTest::initDirect() {
    if (!initConfig()) return false;

    // Start only the CanBus instances we need (transport comes from config/config.yaml).
    std::set<int> neededServers;
    for (uint16_t id : motorIds_) neededServers.insert(serverIdForMotor(id));
    for (int sid : neededServers) {
        hal::init::InitializeCANAPI(sid);
    }

    // Subscribe callbacks and bind device IPs.
    for (uint16_t id : motorIds_) {
        auto state = std::make_unique<DirectMotorState>();
        state->id = id;
        state->serverId = serverIdForMotor(id);
        state->app = this;
        state->limits = opts_.limits;

        client_observer_t<uint8_t> observer;
        observer.packetHandler = &DirectMotorState::onPacket;
        observer.packetCtx = state.get();
        CanBus::getInstance(state->serverId).bindDevice(id);
        CanBus::getInstance(state->serverId).subscribe(id, observer);
        directStates_[id] = std::move(state);
    }

    std::this_thread::sleep_for(50ms);
    return true;
}

bool DamiaoMotorTest::initStack() {
    if (!initConfig()) return false;

    // Initialize the CAN/CanBus stack for both legs without bringing up
    // the full robot HAL (no DriverStation wait).
    hal::init::InitializeCANAPI(0);
    hal::init::InitializeCANAPI(1);
    std::this_thread::sleep_for(50ms);

    for (uint16_t id : motorIds_) {
        auto motor = std::make_shared<Motor>(MotorType::DM8009, id, nullptr);
        stackMotors_.push_back(motor);
        stackMotorById_[id] = motor;
    }
    std::this_thread::sleep_for(50ms);
    return true;
}

bool DamiaoMotorTest::init(const Options& opts) {
    opts_ = opts;
    motorIds_ = opts.motorIds;

    if (opts_.mode == Options::Direct) {
        return initDirect();
    } else {
        return initStack();
    }
}

void DamiaoMotorTest::cleanup() {
    if (opts_.mode == Options::Direct) {
        for (uint16_t id : motorIds_) {
            auto it = directStates_.find(id);
            if (it == directStates_.end()) continue;
            auto disable = damiao::pack_disable();
            uint16_t canId = damiao::mit_can_id(id);
            sendDirectCommand(id, disable, canId, "cleanup");
        }
    } else {
        for (auto& [id, motor] : stackMotorById_) {
            if (motor) motor->disableMotor();
        }
    }
    std::this_thread::sleep_for(50ms);
}

bool DamiaoMotorTest::sendDirectCommand(uint16_t id, const std::array<uint8_t, 8>& data,
                                        uint16_t canId, const std::string& cmdType) {
    auto it = directStates_.find(id);
    if (it == directStates_.end()) {
        std::cerr << "Unknown motor id " << id << "\n";
        return false;
    }
    auto& state = it->second;

    CANFrameId frameId;
    frameId.deviceId = id;
    frameId.forwardCANId = canId;
    frameId.replyCANId = id + 0x10;
    frameId.hanlde = 0;

    int32_t status = 0;
    {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->lastSendNs = mercury::get_monotonic_ns();
        state->lastCommandType = cmdType;
        state->hasParam = false;
    }

    CanBus::getInstance(state->serverId).sendMsg(frameId, data.data(), 8, false, &status);
    if (status != 0) {
        std::cerr << "sendMsg failed for motor " << id << " status=" << status << "\n";
        return false;
    }
    {
        std::lock_guard<std::mutex> lock(state->mutex);
        ++state->commandsSent;
    }
    return true;
}

bool DamiaoMotorTest::directWaitResponse(uint16_t id, uint64_t timeoutMs) {
    auto it = directStates_.find(id);
    if (it == directStates_.end()) return false;
    auto& state = it->second;

    uint64_t start = mercury::get_monotonic_ns();
    uint64_t deadline = start + timeoutMs * 1'000'000ULL;
    uint64_t lastCount;
    {
        std::lock_guard<std::mutex> lock(state->mutex);
        lastCount = state->feedbacksReceived;
    }

    while (mercury::get_monotonic_ns() < deadline) {
        std::this_thread::sleep_for(1ms);
        std::lock_guard<std::mutex> lock(state->mutex);
        if (state->feedbacksReceived > lastCount) return true;
    }
    return false;
}

bool DamiaoMotorTest::stackSendEnable(uint16_t id, bool enable) {
    auto it = stackMotorById_.find(id);
    if (it == stackMotorById_.end()) {
        std::cerr << "Unknown motor id " << id << "\n";
        return false;
    }
    if (enable) it->second->enableMotor();
    else it->second->disableMotor();
    return stackWaitFeedback(id, 500, enable ? "enable" : "disable");
}

bool DamiaoMotorTest::stackSendMit(uint16_t id, const std::map<std::string, double>& args) {
    auto it = stackMotorById_.find(id);
    if (it == stackMotorById_.end()) {
        std::cerr << "Unknown motor id " << id << "\n";
        return false;
    }
    MITParam mit;
    mit.q = args.count("q") ? args.at("q") : 0.0;
    mit.dq = args.count("v") ? args.at("v") : 0.0;
    mit.tau = args.count("t") ? args.at("t") : 0.0;
    mit.kp = args.count("kp") ? args.at("kp") : 0.0;
    mit.kd = args.count("kd") ? args.at("kd") : 0.0;
    it->second->setMitControl(mit);
    return stackWaitFeedback(id, 500, "mit");
}

bool DamiaoMotorTest::stackSendPosVel(uint16_t id, const std::map<std::string, double>& args) {
    double q = args.count("q") ? args.at("q") : 0.0;
    double v = args.count("v") ? args.at("v") : 0.0;
    auto data = damiao::pack_posvel(q, v);
    // Motor::setPosvelControl() does not set the PosVel CAN ID offset, so send
    // the PosVel frame directly over CanBus and let the Motor subscriber
    // receive the state feedback.
    return sendStackUdpCommand(id, data, damiao::posvel_can_id(id), "posvel");
}

bool DamiaoMotorTest::stackSendVelocity(uint16_t id, double v) {
    auto data = damiao::pack_velocity(v);
    return sendStackUdpCommand(id, data, damiao::velocity_can_id(id), "vel");
}

bool DamiaoMotorTest::stackSendPosForce(uint16_t id, const std::map<std::string, double>& args) {
    double q = args.count("q") ? args.at("q") : 0.0;
    double vlim = args.count("vlim") ? args.at("vlim") : 0.0;
    double ilim = args.count("ilim") ? args.at("ilim") : 0.0;
    auto data = damiao::pack_posforce(q, vlim, ilim);
    return sendStackUdpCommand(id, data, damiao::posforce_can_id(id), "posforce");
}

bool DamiaoMotorTest::stackGetParam(uint16_t id, uint8_t rid) {
    auto it = stackMotorById_.find(id);
    if (it == stackMotorById_.end()) {
        std::cerr << "Unknown motor id " << id << "\n";
        return false;
    }
    it->second->getRegParam(rid);
    if (stackWaitFeedback(id, 500, "get")) {
        double val = it->second->getParam(rid);
        std::cout << "  motor " << id << " RID 0x" << std::hex << static_cast<int>(rid)
                  << std::dec << " = " << val;
        if (damiao::is_int_param(rid)) std::cout << " (int)";
        std::cout << "\n";
        return true;
    }
    std::cerr << "  timeout waiting for param response\n";
    return false;
}

bool DamiaoMotorTest::stackWriteParam(uint16_t id, uint8_t rid, double value) {
    auto data = damiao::pack_write_param(id, rid, value);
    return sendStackUdpCommand(id, data, damiao::param_can_id(), "write");
}

bool DamiaoMotorTest::stackWaitFeedback(uint16_t id, uint64_t timeoutMs, const std::string& cmdType) {
    auto it = stackMotorById_.find(id);
    if (it == stackMotorById_.end()) return false;
    auto& motor = it->second;
    uint64_t start = mercury::get_monotonic_ns();
    uint64_t deadline = start + timeoutMs * 1'000'000ULL;
    // Register reads/writes answer with a parameter frame, everything else with state feedback.
    const bool param = (cmdType == "get" || cmdType == "write");
    uint64_t prev = param ? motor->getParamsReceived() : motor->getFeedbacksReceived();

    while (mercury::get_monotonic_ns() < deadline) {
        uint64_t count = param ? motor->getParamsReceived() : motor->getFeedbacksReceived();
        if (count > prev) {
            uint64_t latency = (mercury::get_monotonic_ns() - start) / 1000ULL;
            recordLatency(cmdType, latency);
            return true;
        }
        std::this_thread::sleep_for(1ms);
    }
    return false;
}

bool DamiaoMotorTest::sendStackUdpCommand(uint16_t id, const std::array<uint8_t, 8>& data,
                                          uint16_t canId, const std::string& cmdType) {
    auto it = stackMotorById_.find(id);
    if (it == stackMotorById_.end()) {
        std::cerr << "Unknown motor id " << id << "\n";
        return false;
    }
    int sid = serverIdForMotor(id);
    CANFrameId frameId;
    frameId.deviceId = id;
    frameId.forwardCANId = canId;
    frameId.replyCANId = id + 0x10;
    frameId.hanlde = 0;
    int32_t status = 0;
    CanBus::getInstance(sid).sendMsg(frameId, data.data(), 8, false, &status);
    if (status != 0) {
        std::cerr << "sendStackUdpCommand failed for motor " << id << " status=" << status << "\n";
        return false;
    }
    ++stackExtraSent_[id];
    return stackWaitFeedback(id, 500, cmdType);
}

void DamiaoMotorTest::printMotorStatus(uint16_t id, std::ostream& os) {
    if (opts_.mode == Options::Direct) {
        auto it = directStates_.find(id);
        if (it == directStates_.end()) return;
        std::lock_guard<std::mutex> lock(it->second->mutex);
        const auto& fb = it->second->lastFeedback;
        os << "motor " << id << " status=0x" << std::hex << fb.status << std::dec
           << " pos=" << fb.position << " vel=" << fb.velocity << " tau=" << fb.torque
           << " t_mos=" << fb.t_mos << " t_rotor=" << fb.t_rotor
           << " sent=" << it->second->commandsSent
           << " recv=" << it->second->feedbacksReceived << "\n";
    } else {
        auto it = stackMotorById_.find(id);
        if (it == stackMotorById_.end()) return;
        auto& m = it->second;
        uint64_t sent = m->getCommandsSent() + stackExtraSent_[id];
        os << "motor " << id << " status=0x" << std::hex << m->getState() << std::dec
           << " pos=" << m->getPosition() << " vel=" << m->getVelocity()
           << " tau=" << m->getTorque()
           << " t_mos=" << m->getStateTmos() << " t_rotor=" << m->getStateTrotor()
           << " sent=" << sent
           << " recv=" << m->getFeedbacksReceived() << "\n";
    }
}

static std::map<std::string, double> parseKeyValues(const std::vector<std::string>& tokens) {
    std::map<std::string, double> result;
    for (const auto& tok : tokens) {
        auto pos = tok.find('=');
        if (pos == std::string::npos) continue;
        std::string key = tok.substr(0, pos);
        std::string valStr = tok.substr(pos + 1);
        double val;
        if (parseDouble(valStr, val)) result[key] = val;
    }
    return result;
}

bool DamiaoMotorTest::executeCommand(const std::string& line) {
    auto tokens = split(line, ' ');
    if (tokens.empty()) return true;
    std::string cmd = tokens[0];
    if (cmd.empty() || cmd[0] == '#') return true;

    if (cmd == "quit" || cmd == "exit") {
        g_running = false;
        return false;
    }
    if (cmd == "help") {
        printUsage("DamiaoMotorTest");
        return true;
    }
    if (cmd == "report") {
        printReport();
        return true;
    }

    if (tokens.size() < 2) {
        std::cerr << "Missing motor id\n";
        return true;
    }
    int idInt;
    if (!parseInt(tokens[1], idInt)) {
        std::cerr << "Invalid motor id: " << tokens[1] << "\n";
        return true;
    }
    uint16_t id = static_cast<uint16_t>(idInt);

    if (cmd == "status") {
        printMotorStatus(id, std::cout);
        return true;
    }

    if (cmd == "enable") {
        if (opts_.mode == Options::Direct) {
            sendDirectCommand(id, damiao::pack_enable(), damiao::mit_can_id(id), "enable");
            directWaitResponse(id, 500);
        } else {
            stackSendEnable(id, true);
        }
        printMotorStatus(id, std::cout);
        return true;
    }

    if (cmd == "disable") {
        if (opts_.mode == Options::Direct) {
            sendDirectCommand(id, damiao::pack_disable(), damiao::mit_can_id(id), "disable");
            directWaitResponse(id, 500);
        } else {
            stackSendEnable(id, false);
        }
        printMotorStatus(id, std::cout);
        return true;
    }

    if (cmd == "save" || cmd == "save_zero") {
        if (opts_.mode == Options::Direct) {
            sendDirectCommand(id, damiao::pack_save_zero(), damiao::mit_can_id(id), "save_zero");
            directWaitResponse(id, 500);
        } else {
            std::cerr << "save_zero not implemented in stack mode\n";
        }
        return true;
    }

    if (cmd == "clear" || cmd == "clear_error") {
        if (opts_.mode == Options::Direct) {
            sendDirectCommand(id, damiao::pack_clear_error(), damiao::mit_can_id(id), "clear_error");
            directWaitResponse(id, 500);
        } else {
            std::cerr << "clear_error not implemented in stack mode\n";
        }
        return true;
    }

    if (cmd == "mit" || cmd == "posvel" || cmd == "vel" || cmd == "posforce") {
        if (!opts_.allowMotion) {
            std::cerr << "Motion commands require --allow-motion\n";
            return true;
        }
        auto kvs = parseKeyValues(tokens);
        if (cmd == "mit") {
            double q = kvs.count("q") ? kvs["q"] : 0.0;
            double v = kvs.count("v") ? kvs["v"] : 0.0;
            double t = kvs.count("t") ? kvs["t"] : 0.0;
            double kp = kvs.count("kp") ? kvs["kp"] : 0.0;
            double kd = kvs.count("kd") ? kvs["kd"] : 0.0;
            if (opts_.mode == Options::Direct) {
                auto data = damiao::pack_mit_control(q, v, t, kp, kd, opts_.limits);
                sendDirectCommand(id, data, damiao::mit_can_id(id), "mit");
                directWaitResponse(id, 500);
            } else {
                stackSendMit(id, kvs);
            }
        } else if (cmd == "posvel") {
            double q = kvs.count("q") ? kvs["q"] : 0.0;
            double v = kvs.count("v") ? kvs["v"] : 0.0;
            if (opts_.mode == Options::Direct) {
                auto data = damiao::pack_posvel(q, v);
                sendDirectCommand(id, data, damiao::posvel_can_id(id), "posvel");
                directWaitResponse(id, 500);
            } else {
                stackSendPosVel(id, kvs);
            }
        } else if (cmd == "vel") {
            double v = kvs.count("v") ? kvs["v"] : 0.0;
            if (opts_.mode == Options::Direct) {
                auto data = damiao::pack_velocity(v);
                sendDirectCommand(id, data, damiao::velocity_can_id(id), "vel");
                directWaitResponse(id, 500);
            } else {
                stackSendVelocity(id, v);
            }
        } else if (cmd == "posforce") {
            double q = kvs.count("q") ? kvs["q"] : 0.0;
            double vlim = kvs.count("vlim") ? kvs["vlim"] : 0.0;
            double ilim = kvs.count("ilim") ? kvs["ilim"] : 0.0;
            if (opts_.mode == Options::Direct) {
                auto data = damiao::pack_posforce(q, vlim, ilim);
                sendDirectCommand(id, data, damiao::posforce_can_id(id), "posforce");
                directWaitResponse(id, 500);
            } else {
                stackSendPosForce(id, kvs);
            }
        }
        printMotorStatus(id, std::cout);
        return true;
    }

    if (cmd == "get") {
        if (tokens.size() < 3) {
            std::cerr << "Usage: get <id> <RID>\n";
            return true;
        }
        int rid;
        if (!parseInt(tokens[2], rid) || rid < 0 || rid > 255) {
            std::cerr << "Invalid RID: " << tokens[2] << "\n";
            return true;
        }
        if (opts_.mode == Options::Direct) {
            auto data = damiao::pack_query_param(id, static_cast<uint8_t>(rid));
            sendDirectCommand(id, data, damiao::param_can_id(), "get");
            if (directWaitResponse(id, 500)) {
                auto it = directStates_.find(id);
                if (it != directStates_.end()) {
                    std::lock_guard<std::mutex> lock(it->second->mutex);
                    if (it->second->hasParam) {
                        std::cout << "  motor " << id << " RID 0x" << std::hex << static_cast<int>(it->second->lastParam.rid)
                                  << std::dec << " = " << it->second->lastParam.value;
                        if (it->second->lastParam.is_int) std::cout << " (int)";
                        std::cout << "\n";
                    } else {
                        std::cout << "  get response received (no param data)\n";
                    }
                }
            } else {
                std::cerr << "  get timeout\n";
            }
        } else {
            stackGetParam(id, static_cast<uint8_t>(rid));
        }
        return true;
    }

    if (cmd == "write") {
        if (!opts_.allowWrite) {
            std::cerr << "Write commands require --allow-write\n";
            return true;
        }
        if (tokens.size() < 4) {
            std::cerr << "Usage: write <id> <RID> <value>\n";
            return true;
        }
        int rid;
        double value;
        if (!parseInt(tokens[2], rid) || rid < 0 || rid > 255 ||
            !parseDouble(tokens[3], value)) {
            std::cerr << "Invalid write arguments\n";
            return true;
        }
        if (opts_.mode == Options::Direct) {
            auto data = damiao::pack_write_param(id, static_cast<uint8_t>(rid), value);
            sendDirectCommand(id, data, damiao::param_can_id(), "write");
            directWaitResponse(id, 500);
        } else {
            stackWriteParam(id, static_cast<uint8_t>(rid), value);
        }
        return true;
    }

    std::cerr << "Unknown command: " << cmd << "\n";
    return true;
}

void DamiaoMotorTest::runInteractive() {
    std::cout << "DamiaoMotorTest " << (opts_.mode == Options::Direct ? "direct" : "stack")
              << " mode. Type 'help' or 'quit'.\n";
    while (g_running) {
        std::cout << "> " << std::flush;
        std::string line;
        if (!std::getline(std::cin, line)) break;
        if (!executeCommand(line)) break;
    }
    if (opts_.report) printReport();
}

void DamiaoMotorTest::runScript() {
    std::ifstream file(opts_.scriptPath);
    if (!file) {
        std::cerr << "Cannot open script: " << opts_.scriptPath << "\n";
        return;
    }
    std::string line;
    while (g_running && std::getline(file, line)) {
        line = trim(line);
        if (line.empty() || line[0] == '#') continue;

        std::cout << "# " << line << "\n";
        if (!executeCommand(line)) break;
    }
    if (opts_.report) printReport();
}

void DamiaoMotorTest::run() {
    if (!opts_.scriptPath.empty()) runScript();
    else runInteractive();
}

void DamiaoMotorTest::printReport() {
    std::cout << "\n==================== DamiaoMotorTest Report ====================\n";

    {
        std::lock_guard<std::mutex> lock(latencyMutex_);
        std::ostringstream ss;
        ss << "Latency (us):\n";
        ss << std::setw(12) << "cmd" << std::setw(8) << "count"
           << std::setw(10) << "avg" << std::setw(10) << "min"
           << std::setw(10) << "max" << "\n";
        for (const auto& [cmd, stats] : latencyStats_) {
            ss << std::setw(12) << cmd << std::setw(8) << stats.count
               << std::setw(10) << std::fixed << std::setprecision(1) << stats.avg()
               << std::setw(10) << (stats.count ? stats.min_us : 0)
               << std::setw(10) << (stats.count ? stats.max_us : 0) << "\n";
        }
        std::cout << ss.str();
    }

    std::cout << "\nPer-motor summary:\n";
    for (uint16_t id : motorIds_) {
        printMotorStatus(id, std::cout);
    }
    std::cout << "==================================================================\n\n";
}

// ============================================================================
// Signal handling
// ============================================================================

static void signalThreadFunc() {
    sigset_t set;
    sigemptyset(&set);
    sigaddset(&set, SIGINT);
    sigaddset(&set, SIGTERM);
    int sig;
    if (sigwait(&set, &sig) == 0) {
        std::cerr << "\nSignal " << sig << " received, disabling motors...\n";
        g_running = false;
        auto* app = g_app.load();
        if (app) app->cleanup();
        std::_Exit(1);
    }
}

// ============================================================================
// main
// ============================================================================

int main(int argc, char* argv[]) {
    Options opts;
    if (!parseArgs(argc, argv, opts)) {
        printUsage(argv[0]);
        return 1;
    }

    // Block signals before starting threads; a dedicated thread waits for them.
    sigset_t set;
    sigemptyset(&set);
    sigaddset(&set, SIGINT);
    sigaddset(&set, SIGTERM);
    pthread_sigmask(SIG_BLOCK, &set, nullptr);
    std::thread signalThread(signalThreadFunc);
    signalThread.detach();

    DamiaoMotorTest app;
    g_app.store(&app);

    if (!app.init(opts)) {
        std::cerr << "Initialization failed\n";
        return 1;
    }

    app.run();

    g_app = nullptr;
    return 0;
}
