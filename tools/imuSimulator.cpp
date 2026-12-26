/*
# Reduced IMU Simulator: Acc + Gyro + Quaternion Only

## Revised Data Layout

The LPMS-IG1 supports configurable data channels via the `SET_TRANSMIT_DATA` command [1]. The full 32-bit float channel assignment table includes accelerometer (channels 1-3), gyroscope (channels 7-9), magnetometer (channels 25-27), quaternion (channels 34-37), and Euler angles (channels 38-40) [1]. By disabling magnetometer and Euler angle transmission, only **10 float32 values** remain, requiring **5 CAN frames** instead of 8.

### Original Layout (16 floats, 8 frames) [2]

| CAN ID | Slot 0 | Slot 1 | Status |
|:------:|--------|--------|:------:|
| 0x514 | accX | accY | ✅ Keep |
| 0x515 | accZ | gyroX | ✅ Keep |
| 0x516 | gyroY | gyroZ | ✅ Keep |
| 0x517 | magX | magY | ❌ Remove |
| 0x518 | magZ | eulerX | ❌ Remove |
| 0x519 | eulerY | eulerZ | ❌ Remove |
| 0x51A | quatW | quatX | ✅ Keep |
| 0x51B | quatY | quatZ | ✅ Keep |

### Revised Layout (10 floats, 5 frames)

With magnetometer and Euler removed, the remaining channels are repacked sequentially into 5 CAN frames starting from the same base ID (0x514) [1][2]:

| CAN ID | Offset | Slot 0 | Slot 1 | Unit | Channel [1] |
|:------:|:------:|--------|--------|------|:-----------:|
| 0x514 | 0 | accX | accY | g | 1, 2 |
| 0x515 | 1 | accZ | gyroX | g, dps | 3, 7 |
| 0x516 | 2 | gyroY | gyroZ | dps | 8, 9 |
| 0x517 | 3 | quatW | quatX | — | 34, 35 |
| 0x518 | 4 | quatY | quatZ | — | 36, 37 |

This gives the ImuReader a CAN ID range of `[0x514, 0x518]` — 5 frames instead of 8 [2][4].

The 7D state vector exposed to the Mercury Controller remains `[eulerX, eulerY, eulerZ, quatW, quatX, quatY, quatZ]` [2], but since Euler angles are no longer transmitted, they must be **computed from the quaternion** on the receiver side.

## Complete Implementation

*/

/**
 * @file imu_simulator.cpp
 * @brief LPMS-IG1 IMU Simulator — CAN-over-UDP (Reduced: Acc+Gyro+Quat)
 *
 * Simulates an LPMS-IG1 IMU sensor streaming 5 sequential CAN frames
 * per measurement cycle at 500Hz using 32-bit float precision.
 * Transmits only accelerometer, gyroscope, and quaternion — magnetometer
 * and Euler angles are disabled.
 *
 * Data channels enabled (per SET_TRANSMIT_DATA bitmask [1]):
 *   Bit 0: Accelerometer raw data (channels 1-3: accX/Y/Z in g)
 *   Bit 2: GyroI raw data (channels 7-9: gyroX/Y/Z in dps)
 *   Bit 11: Quaternion orientation (channels 34-37: quatW/X/Y/Z)
 *   Bit 8 (mag): DISABLED
 *   Bit 12 (euler): DISABLED
 *
 * CAN frame layout (3 frames × 2 float32 = 6 values per cycle):
 *   Frame 0x515: gyroX, gyroY       (angular velocity, rad/s)
 *   Frame 0x516: gyroZ, accX        (angular velocity, calibrated accelerometer)
 *   Frame 0x517: accY, accZ         (calibrated accelerometer, g, device gravity-direction
 *                                    convention: z = -1 g upright; ImuReader negates it)
 *
 * CAN-over-UDP frame format (13 bytes, same as DamiaoSimulator [7]):
 *   Byte 0:    DLC (0x08)
 *   Bytes 1-4: CAN ID (big-endian, 4 bytes)
 *   Bytes 5-12: CAN Data (8 bytes = 2 × float32, little-endian)
 *
 * Architecture context:
 *   - IMU shares UDP port 8887 with UdpServer 0 (left leg motors) [2][3]
 *   - ImuReader filters by CAN ID range [base..base+N) [4]
 *   - Motor receive IDs are 0x11-0x1C — no overlap with IMU 0x514+ [2]
 *   - DamiaoSimulator IMU mode sends messages with 250us inter-frame [7]
 *
 * Build:
 *   g++ -O2 -std=c++20 -pthread -lrt -lm -o imu_simulator imu_simulator.cpp
 *
 * Usage:
 *   ./imu_simulator -local 8886 -remote 8887
 *   ./imu_simulator -freq 500 -base_id 0x514 -local 8886 -remote 8887
 */

#include <arpa/inet.h>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cerrno>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include "imu_capture_sample.h"
#include <algorithm>
#include <csignal>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <thread>
#include <unistd.h>

using namespace std::chrono_literals;

// ============================================================
// IMU Configuration
// ============================================================

// Sequential CAN mode start ID — default 0x514 (1300 decimal) [1]
static constexpr uint32_t DEFAULT_CAN_BASE_ID = 0x515;

// Reduced frame count: acc(3) + gyro(3) + quat(4) = 10 floats = 5 frames
// Original was 8 frames for 16 floats [2]
static constexpr int NUM_CAN_FRAMES = 3;

// 2 float32 values per CAN frame (32-bit precision mode) [1]
static constexpr int FLOATS_PER_FRAME = 2;

// Total float32 values per cycle: 5 frames × 2 = 10
static constexpr int TOTAL_FLOATS = NUM_CAN_FRAMES * FLOATS_PER_FRAME;

// CAN-over-UDP frame size [7]
static constexpr int CAN_FRAME_SIZE = 13;

// Default streaming frequency [1]
static constexpr int DEFAULT_FREQ_HZ = 500;  // LPMS-IG1 streaming rate on can1 (1500 frames/s)

// Inter-frame delay: 250us between messages [7]
// "std::this_thread::sleep_for(250us)" [7]
static constexpr int INTER_FRAME_US = 250;

// ============================================================
// Simulated IMU Sensor State
// ============================================================

struct ImuState {
    // Accelerometer (g) — channels 1-3 [1]
    float accX  = 0.0f;
    float accY  = 0.0f;
    float accZ  = 1.0f;   // Gravity along Z at rest

    // Gyroscope (degrees per second) — channels 7-9 [1]
    float gyroX = 0.0f;
    float gyroY = 0.0f;
    float gyroZ = 0.0f;

    // Quaternion (unitless) — channels 34-37 [1]
    float quatW = 1.0f;
    float quatX = 0.0f;
    float quatY = 0.0f;
    float quatZ = 0.0f;

    /**
     * Update simulated IMU state with gentle sinusoidal motion.
     *
     * Euler angles are computed internally for quaternion generation
     * but NOT transmitted — the receiver must derive Euler from
     * quaternion if needed.
     *
     * Euler angle definition [1]:
     *   Roll: rotation around global X, -180° to 180°
     *   Pitch: rotation around global Y, -90° to 90°
     *   Yaw: rotation around global Z
     *   ZYX global type (aerospace sequence) [1]
     */
    void update(uint64_t cycle, double freq_hz) {
        double t = static_cast<double>(cycle) / freq_hz;

        // Internal Euler angles for quaternion computation (not transmitted)
        double roll  = 5.0 * std::sin(2.0 * M_PI * 0.3 * t);   // ±5 deg
        double pitch = 3.0 * std::sin(2.0 * M_PI * 0.5 * t);   // ±3 deg
        double yaw   = 2.0 * std::sin(2.0 * M_PI * 0.1 * t);   // ±2 deg

        // Quaternion from Euler (ZYX aerospace sequence) [1]
        double r = roll  * M_PI / 180.0 / 2.0;
        double p = pitch * M_PI / 180.0 / 2.0;
        double y = yaw   * M_PI / 180.0 / 2.0;

        double cr = std::cos(r), sr = std::sin(r);
        double cp = std::cos(p), sp = std::sin(p);
        double cy = std::cos(y), sy = std::sin(y);

        quatW = static_cast<float>(cr * cp * cy + sr * sp * sy);
        quatX = static_cast<float>(sr * cp * cy - cr * sp * sy);
        quatY = static_cast<float>(cr * sp * cy + sr * cp * sy);
        quatZ = static_cast<float>(cr * cp * sy - sr * sp * cy);

        // Normalize quaternion to unit length
        float norm = std::sqrt(quatW*quatW + quatX*quatX +
                               quatY*quatY + quatZ*quatZ);
        if (norm > 0.0f) {
            quatW /= norm;
            quatX /= norm;
            quatY /= norm;
            quatZ /= norm;
        }

        // Gyroscope — angular velocity (dps) [1]
        gyroX = static_cast<float>(
            5.0 * 2.0 * M_PI * 0.3 * std::cos(2.0 * M_PI * 0.3 * t));
        gyroY = static_cast<float>(
            3.0 * 2.0 * M_PI * 0.5 * std::cos(2.0 * M_PI * 0.5 * t));
        gyroZ = static_cast<float>(
            2.0 * 2.0 * M_PI * 0.1 * std::cos(2.0 * M_PI * 0.1 * t));

        // Accelerometer — gravity + tilt effect (g) [1]
        float roll_rad  = static_cast<float>(roll * M_PI / 180.0);
        float pitch_rad = static_cast<float>(pitch * M_PI / 180.0);
        accX = -std::sin(pitch_rad);
        accY =  std::sin(roll_rad) * std::cos(pitch_rad);
        accZ =  std::cos(roll_rad) * std::cos(pitch_rad);
    }

    /**
     * Pack 10 float32 values into the reduced canonical order:
     *
     *   Frame 0x514: slot[0]=accX,  slot[1]=accY
     *   Frame 0x515: slot[2]=accZ,  slot[3]=gyroX
     *   Frame 0x516: slot[4]=gyroY, slot[5]=gyroZ
     *   Frame 0x517: slot[6]=quatW, slot[7]=quatX
     *   Frame 0x518: slot[8]=quatY, slot[9]=quatZ
     *
     * Magnetometer (channels 25-27) and Euler (channels 38-40)
     * are NOT included [1].
     */
    void pack(float values[TOTAL_FLOATS]) const {
        // Device channel order: gyroscope (3) then accelerometer (3). The real LPMS-IG1 reports the
        // gravity direction, the negative of the specific force modelled above (z = -1 g upright, bench
        // 2026-12-26), and ImuReader negates it back (imu.acc_convention gravity_vector): send what the
        // device sends so the reader's conversion is exercised.
        values[0] = gyroX;   values[1] = gyroY;    // Frame base+0 (0x515)
        values[2] = gyroZ;   values[3] = -accX;    // Frame base+1 (0x516)
        values[4] = -accY;   values[5] = -accZ;    // Frame base+2 (0x517)
        // The quaternion is still simulated for the state model but not
        // transmitted: the device sends gyro + linear acc only, 3 frames per cycle.
    }
};

// ============================================================
// CAN-over-UDP Frame Builder
// ============================================================

/**
 * Build a 13-byte CAN-over-UDP frame [7].
 *
 * Format matches the DamiaoSimulator [7]:
 *   Byte 0:    DLC (0x08)
 *   Bytes 1-4: CAN ID (big-endian)
 *   Bytes 5-8: float32 slot 0 (little-endian)
 *   Bytes 9-12: float32 slot 1 (little-endian)
 */
static void build_can_frame(uint8_t frame[CAN_FRAME_SIZE],
                             uint32_t can_id,
                             float value0, float value1) {
    frame[0] = 0x08;  // DLC [7]

    // CAN ID big-endian [7]
    frame[1] = (can_id >> 24) & 0xFF;
    frame[2] = (can_id >> 16) & 0xFF;
    frame[3] = (can_id >> 8)  & 0xFF;
    frame[4] = can_id & 0xFF;

    // 2 × float32 little-endian [1]
    std::memcpy(&frame[5], &value0, sizeof(float));
    std::memcpy(&frame[9], &value1, sizeof(float));
}

// ============================================================
// IMU Simulator
// ============================================================

// One CAN frame from a device capture (test/LPMS_IG2.csv), replayed verbatim.
struct ReplayFrame {
    uint32_t id;
    uint8_t len;
    uint8_t data[8];
};

class ImuSimulator {
public:
    ImuSimulator(int localPort, int remotePort,
                 uint32_t baseCanId, int freqHz,
                 std::string canIf = "")
        : localPort_(localPort),
          remotePort_(remotePort),
          baseCanId_(baseCanId),
          freqHz_(freqHz),
          canIf_(std::move(canIf)) {
        cyclePeriodUs_ = 1'000'000 / freqHz;
    }

    ~ImuSimulator() {
        if (sockfd_ >= 0) close(sockfd_);
    }

    /**
     * Default stream: the 2 s chunk of the real device capture compiled into
     * tools/imu_capture_sample.h (500 cycles, 250 Hz), looped. No file needed
     * at run time, so the service never depends on a capture being present.
     */
    void loadEmbeddedSample() {
        replayCycles_.clear();
        for (size_t c = 0; c < kImuCaptureSampleCycles; c++) {
            std::vector<ReplayFrame> cycle;
            for (int f = 0; f < NUM_CAN_FRAMES; f++) {
                ReplayFrame fr{};
                fr.id = baseCanId_ + static_cast<uint32_t>(f);
                fr.len = 8;
                memcpy(fr.data, &kImuCaptureSample[c][f * 2], 4);
                memcpy(fr.data + 4, &kImuCaptureSample[c][f * 2 + 1], 4);
                cycle.push_back(fr);
            }
            replayCycles_.push_back(cycle);
        }
        replayPath_ = "embedded capture sample";
        printf("Replay: embedded device capture, %zu cycles (%.1f s at %d Hz), looped\n",
               replayCycles_.size(), replayCycles_.size() / static_cast<double>(freqHz_), freqHz_);
    }

    /**
     * Load a CAN capture (CSV as exported by the bus analyser: quoted fields,
     * ID in column 6 like "0X515", DLC in column 8, hex payload in column 9)
     * and replay its frames instead of the synthetic model. Frames are grouped
     * into cycles starting at the lowest CAN ID in the file; the first partial
     * cycle and a trailing partial cycle are dropped. The file is looped.
     */
    bool loadReplay(const std::string& path) {
        std::ifstream in(path);
        if (!in) {
            fprintf(stderr, "Cannot open replay file %s\n", path.c_str());
            return false;
        }
        std::vector<ReplayFrame> frames;
        std::string line;
        std::getline(in, line);  // header
        while (std::getline(in, line)) {
            std::vector<std::string> cols;
            std::string cur;
            bool inQuotes = false;
            for (char ch : line) {
                if (ch == '"') { inQuotes = !inQuotes; continue; }
                if (ch == ',' && !inQuotes) { cols.push_back(cur); cur.clear(); continue; }
                cur += ch;
            }
            cols.push_back(cur);
            if (cols.size() < 9) continue;
            ReplayFrame f{};
            f.id = static_cast<uint32_t>(strtoul(cols[5].c_str(), nullptr, 16));
            int dlc = atoi(cols[7].c_str());
            if (dlc < 0 || dlc > 8) continue;
            f.len = static_cast<uint8_t>(dlc);
            std::istringstream hex(cols[8]);
            std::string byte;
            int i = 0;
            while (i < f.len && hex >> byte) {
                f.data[i++] = static_cast<uint8_t>(strtoul(byte.c_str(), nullptr, 16));
            }
            if (i != f.len) continue;
            frames.push_back(f);
        }
        if (frames.empty()) {
            fprintf(stderr, "No frames found in %s\n", path.c_str());
            return false;
        }
        uint32_t startId = frames[0].id;
        for (const auto& f : frames) startId = std::min(startId, f.id);
        std::vector<ReplayFrame> cycle;
        bool started = false;
        for (const auto& f : frames) {
            if (f.id == startId) {
                if (started && !cycle.empty()) replayCycles_.push_back(cycle);
                cycle.clear();
                started = true;
            }
            if (started) cycle.push_back(f);
        }
        if (!replayCycles_.empty() && cycle.size() == replayCycles_.front().size()) {
            replayCycles_.push_back(cycle);
        }
        if (replayCycles_.empty()) {
            fprintf(stderr, "No complete cycles in %s\n", path.c_str());
            return false;
        }
        replayPath_ = path;
        baseCanId_ = startId;
        printf("Replay: %s, %zu frames, %zu cycles of %zu frames, CAN IDs 0x%03X..0x%03X\n",
               path.c_str(), frames.size(), replayCycles_.size(), replayCycles_.front().size(),
               startId, startId + static_cast<uint32_t>(replayCycles_.front().size()) - 1);
        return true;
    }

    /**
     * Initialize UDP socket following DamiaoSimulator pattern [7]:
     *   - Non-blocking (fcntl O_NONBLOCK)
     *   - Bind to localhost on localPort
     *   - Remote address = localhost on remotePort
     */
    bool init() {
        if (!canIf_.empty()) return initCan();
        sockfd_ = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        if (sockfd_ < 0) {
            perror("Error creating socket");
            return false;
        }

        fcntl(sockfd_, F_SETFL, O_NONBLOCK);  // [7]

        struct sockaddr_in clientAddr;
        memset(&clientAddr, 0, sizeof(clientAddr));
        clientAddr.sin_family = AF_INET;
        clientAddr.sin_port = htons(localPort_);
        clientAddr.sin_addr.s_addr = inet_addr("127.0.0.1");

        if (bind(sockfd_, (struct sockaddr*)&clientAddr,
                 sizeof(clientAddr)) < 0) {
            perror("Error binding socket");
            close(sockfd_);
            sockfd_ = -1;
            return false;
        }

        memset(&remoteAddr_, 0, sizeof(remoteAddr_));
        remoteAddr_.sin_family = AF_INET;
        remoteAddr_.sin_port = htons(remotePort_);
        remoteAddr_.sin_addr.s_addr = inet_addr("127.0.0.1");

        printf("IMU Simulator (angular velocity + linear acceleration, 3 frames)\n");
        printf("  CAN base ID:    0x%03X (range: 0x%03X - 0x%03X)\n",
               baseCanId_, baseCanId_, baseCanId_ + NUM_CAN_FRAMES - 1);
        printf("  Frequency:      %d Hz\n", freqHz_);
        printf("  Precision:      32-bit float\n");
        printf("  Frames/cycle:   %d (%d float32 values)\n",
               NUM_CAN_FRAMES, TOTAL_FLOATS);
        printf("  Channels:       angular velocity(3) + linear acceleration(3)\n");
        printf("  Disabled:       quaternion, magnetometer, Euler angles\n");
        printf("  Inter-frame:    %d us\n", INTER_FRAME_US);
        printf("  Local port:     %d\n", localPort_);
        printf("  Remote port:    %d\n", remotePort_);
        printf("  Frame size:     %d bytes\n\n", CAN_FRAME_SIZE);

        return true;
    }

    /** SocketCAN mode (-can IFNAME): stream onto a real or virtual CAN interface. */
    bool initCan() {
        sockfd_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
        if (sockfd_ < 0) {
            perror("Error creating CAN socket");
            return false;
        }
        struct ifreq ifr;
        memset(&ifr, 0, sizeof(ifr));
        strncpy(ifr.ifr_name, canIf_.c_str(), IFNAMSIZ - 1);
        if (ioctl(sockfd_, SIOCGIFINDEX, &ifr) < 0) {
            fprintf(stderr, "CAN interface %s not found: %s\n", canIf_.c_str(), strerror(errno));
            close(sockfd_);
            sockfd_ = -1;
            return false;
        }
        // Transmit only: drop everything the bus sends us.
        setsockopt(sockfd_, SOL_CAN_RAW, CAN_RAW_FILTER, nullptr, 0);
        struct sockaddr_can addr;
        memset(&addr, 0, sizeof(addr));
        addr.can_family = AF_CAN;
        addr.can_ifindex = ifr.ifr_ifindex;
        if (bind(sockfd_, (struct sockaddr*)&addr, sizeof(addr)) < 0) {
            perror("Error binding CAN socket");
            close(sockfd_);
            sockfd_ = -1;
            return false;
        }
        printf("IMU Simulator (angular velocity + linear acceleration, 3 frames) on SocketCAN %s\n", canIf_.c_str());
        printf("  CAN base ID:    0x%03X (range: 0x%03X - 0x%03X)\n",
               baseCanId_, baseCanId_, baseCanId_ + NUM_CAN_FRAMES - 1);
        printf("  Frequency:      %d Hz\n\n", freqHz_);
        return true;
    }

    /**
     * Run the IMU streaming loop at the configured frequency.
     *
     * Each cycle [7]:
     *   1. Update simulated IMU state
     *   2. Pack 10 float32 values (acc+gyro+quat)
     *   3. Send 5 CAN frames with 250us between each
     *   4. Sleep until next cycle
     *
     * Total time per cycle at 500Hz = 2000us [7]:
     *   5 frames × 250us inter-frame = 1000us sending
     *   ~1000us remaining for computation + sleep
     */
    void run() {
        printf("Streaming at %d Hz%s (Ctrl+C to stop)...\n\n", freqHz_,
               replayCycles_.empty() ? " (synthetic model)" : " from device capture");

        uint64_t cycle = 0;
        uint64_t totalFramesSent = 0;
        auto startTime = std::chrono::steady_clock::now();
        float values[TOTAL_FLOATS] = {0};

        // Absolute pacing: each cycle starts on its own deadline, so sleep
        // overshoot (100 us and more on a VM) does not accumulate into a lower
        // rate. A cycle that finishes past its next deadline re-bases to now
        // instead of bursting to catch up.
        struct timespec nextTs;
        clock_gettime(CLOCK_MONOTONIC, &nextTs);
        const int64_t cyclePeriodNs = static_cast<int64_t>(cyclePeriodUs_) * 1000;
        auto addNs = [](struct timespec &t, int64_t ns) {
            t.tv_nsec += ns;
            while (t.tv_nsec >= 1'000'000'000L) { t.tv_nsec -= 1'000'000'000L; t.tv_sec++; }
        };

        while (running_) {

            if (!replayCycles_.empty()) {
                // Replay one captured cycle verbatim, looping over the file.
                const auto& frames = replayCycles_[cycle % replayCycles_.size()];
                for (size_t f = 0; f < frames.size(); f++) {
                    if (sendFrame(frames[f].id, frames[f].data)) totalFramesSent++;
                    if (f + 1 < frames.size()) {
                        std::this_thread::sleep_for(std::chrono::microseconds(INTER_FRAME_US));
                    }
                }
                // Decode the first three frames for the status print (gyro then acc).
                for (size_t f = 0; f < frames.size() && f < NUM_CAN_FRAMES; f++) {
                    memcpy(&values[f * 2], frames[f].data, 4);
                    memcpy(&values[f * 2 + 1], frames[f].data + 4, 4);
                }
            } else {
                // Synthetic model: update and pack gyro(3) + acc(3) = 6 floats
                state_.update(cycle, static_cast<double>(freqHz_));
                state_.pack(values);

                for (int f = 0; f < NUM_CAN_FRAMES; f++) {
                    uint8_t payload[8];
                    memcpy(payload, &values[f * FLOATS_PER_FRAME], 4);
                    memcpy(payload + 4, &values[f * FLOATS_PER_FRAME + 1], 4);
                    if (sendFrame(baseCanId_ + f, payload)) totalFramesSent++;
                    if (f < NUM_CAN_FRAMES - 1) {
                        std::this_thread::sleep_for(std::chrono::microseconds(INTER_FRAME_US));
                    }
                }
            }

            cycle++;

            // Periodic status
            if (cycle % (freqHz_ * 2) == 0) {
                auto elapsed = std::chrono::steady_clock::now() - startTime;
                double secs = std::chrono::duration<double>(elapsed).count();

                printf("  [%.1fs] cycles=%lu  frames=%lu  rate=%.1f Hz%s\n"
                       "          gyro=[%.4f, %.4f, %.4f]  acc=[%.4f, %.4f, %.4f]\n",
                       secs, cycle, totalFramesSent, cycle / secs,
                       replayCycles_.empty() ? "" : " (replay)",
                       values[0], values[1], values[2], values[3], values[4], values[5]);
            }

            // Sleep until the next cycle's absolute deadline.
            addNs(nextTs, cyclePeriodNs);
            struct timespec nowTs;
            clock_gettime(CLOCK_MONOTONIC, &nowTs);
            const int64_t behindNs = (nowTs.tv_sec - nextTs.tv_sec) * 1'000'000'000L + (nowTs.tv_nsec - nextTs.tv_nsec);
            if (behindNs >= 0) {
                nextTs = nowTs;  // late by a full cycle or more: re-base, do not burst
            } else {
                while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &nextTs, nullptr) == EINTR && running_) {}
            }
        }

        auto totalElapsed = std::chrono::steady_clock::now() - startTime;
        double totalSecs = std::chrono::duration<double>(totalElapsed).count();
        printf("\nIMU Simulator stopped.\n");
        printf("  Total cycles:      %lu\n", cycle);
        printf("  Total frames:      %lu\n", totalFramesSent);
        printf("  Duration:          %.2f seconds\n", totalSecs);
        printf("  Effective rate:    %.1f Hz\n", cycle / totalSecs);
        printf("  Frame throughput:  %.1f frames/sec\n",
               totalFramesSent / totalSecs);
    }

    void stop() { running_ = false; }

private:
    /// Send one 8-byte CAN payload on the configured transport (UDP bridge format or SocketCAN).
    bool sendFrame(uint32_t canId, const uint8_t payload[8]) {
        if (!canIf_.empty()) {
            struct can_frame cf;
            memset(&cf, 0, sizeof(cf));
            cf.can_id = canId & CAN_SFF_MASK;
            cf.len = 8;
            memcpy(cf.data, payload, 8);
            return write(sockfd_, &cf, sizeof(cf)) == static_cast<ssize_t>(sizeof(cf));
        }
        uint8_t frame[CAN_FRAME_SIZE];
        frame[0] = 0x08;
        frame[1] = (canId >> 24) & 0xFF;
        frame[2] = (canId >> 16) & 0xFF;
        frame[3] = (canId >> 8) & 0xFF;
        frame[4] = canId & 0xFF;
        memcpy(&frame[5], payload, 8);
        return sendto(sockfd_, frame, CAN_FRAME_SIZE, 0, (struct sockaddr*)&remoteAddr_,
                      sizeof(struct sockaddr_in)) == CAN_FRAME_SIZE;
    }

    int sockfd_ = -1;
    int localPort_;
    int remotePort_;
    uint32_t baseCanId_;
    int freqHz_;
    int cyclePeriodUs_;
    struct sockaddr_in remoteAddr_{};
    std::string canIf_;   // non-empty: SocketCAN interface instead of UDP
    std::string replayPath_;
    std::vector<std::vector<ReplayFrame>> replayCycles_;  // non-empty: replay instead of the model
    ImuState state_;
    volatile bool running_ = true;
};

// ============================================================
// Main
// ============================================================

static ImuSimulator* g_simulator = nullptr;
static void signal_handler(int) {
    if (g_simulator) g_simulator->stop();
}

static void printUsage(const char* prog) {
    printf("LPMS-IG1 IMU Simulator (angular velocity + linear acceleration, 3 frames)\n\n");
    printf("Usage: %s [options]\n", prog);
    printf("  -local PORT      Local UDP port (default: 8891)\n");
    printf("  -remote PORT     Remote UDP port (default: 8890)\n");
    printf("  -freq HZ         Streaming frequency (default: 250)\n");
    printf("  -base_id ID      CAN base ID in hex (default: 0x515)\n");
    printf("  -can IFNAME      Send on a SocketCAN interface (e.g. vcan0, can0) instead of UDP\n");
    printf("  -replay FILE     Replay a full bus-analyser CSV capture instead of the built-in 2 s sample\n");
    printf("  -model           Stream the synthetic motion model instead of captured data\n");
    printf("  -h, --help       Show this help\n");
    printf("\nCAN frame layout (3 frames, 6 floats per cycle):\n");
    printf("  0x515: gyroX, gyroY   (angular velocity)\n");
    printf("  0x516: gyroZ, accX    (angular velocity, linear acceleration)\n");
    printf("  0x517: accY, accZ     (linear acceleration)\n");
    printf("  0x518: quatY, quatZ        (unitless)\n");
    printf("\nDisabled channels: magnetometer, Euler angles\n");
    printf("  Euler angles must be derived from quaternion on receiver\n");
}

int main(int argc, char* argv[]) {
    int localPort  = 8891;
    int remotePort = 8890;   // Shares with UdpServer 0 [2][3]
    int freqHz     = DEFAULT_FREQ_HZ;
    uint32_t baseCanId = DEFAULT_CAN_BASE_ID;
    std::string canIf;
    std::string replayPath;
    bool useModel = false;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "-local") == 0 && i + 1 < argc) {
            localPort = atoi(argv[++i]);
            if (localPort <= 0 || localPort > 65535) {
                fprintf(stderr, "Error: invalid local port\n");
                return 1;
            }
        } else if (strcmp(argv[i], "-remote") == 0 && i + 1 < argc) {
            remotePort = atoi(argv[++i]);
            if (remotePort <= 0 || remotePort > 65535) {
                fprintf(stderr, "Error: invalid remote port\n");
                return 1;
            }
        } else if (strcmp(argv[i], "-freq") == 0 && i + 1 < argc) {
            freqHz = atoi(argv[++i]);
            if (freqHz <= 0 || freqHz > 1000) {
                fprintf(stderr, "Error: frequency must be 1-1000 Hz\n");
                return 1;
            }
        } else if (strcmp(argv[i], "-base_id") == 0 && i + 1 < argc) {
            baseCanId = static_cast<uint32_t>(
                strtoul(argv[++i], nullptr, 0));
        } else if (strcmp(argv[i], "-can") == 0 && i + 1 < argc) {
            canIf = argv[++i];
        } else if (strcmp(argv[i], "-replay") == 0 && i + 1 < argc) {
            replayPath = argv[++i];
        } else if (strcmp(argv[i], "-model") == 0) {
            useModel = true;
        } else if (strcmp(argv[i], "-h") == 0 ||
                   strcmp(argv[i], "--help") == 0) {
            printUsage(argv[0]);
            return 0;
        } else {
            fprintf(stderr, "Error: unknown argument: %s\n", argv[i]);
            printUsage(argv[0]);
            return 1;
        }
    }

    signal(SIGINT, signal_handler);
    signal(SIGTERM, signal_handler);

    ImuSimulator sim(localPort, remotePort, baseCanId, freqHz, canIf);
    g_simulator = &sim;

    if (!replayPath.empty()) {
        if (!sim.loadReplay(replayPath)) return 1;
    } else if (!useModel) {
        sim.loadEmbeddedSample();  // default: real device data, no file dependency
    }
    if (!sim.init()) return 1;
    sim.run();

    return 0;
}
/*


## Receiver-Side Impact

The `ImuReader` on the Kuavo actuator side must be updated to match the reduced frame count [2][4]:

| Parameter | Original [2][4] | Revised |
|-----------|:---:|:---:|
| CAN ID range | 0x514 – 0x51B (8 frames) | 0x514 – 0x518 (5 frames) |
| Floats per cycle | 16 | 10 |
| Frame count check | `frame_counter == 8` | `frame_counter == 5` |
| Euler angles | Parsed from frames 0x518-0x519 | **Computed from quaternion** |
| Magnetometer | Parsed from frame 0x517 | **Not available** |

### Euler Derivation from Quaternion

Since Euler angles (channels 38-40) are no longer transmitted, the receiver must compute them from the quaternion using the ZYX aerospace sequence defined in the LPMS-IG1 manual [1]:

```cpp
// ZYX global type (aerospace sequence) [1]
// Roll: rotation around global X, -180° to 180°
// Pitch: rotation around global Y, -90° to 90°
float roll  = atan2(2*(quatW*quatX + quatY*quatZ),
                    1 - 2*(quatX*quatX + quatY*quatY));
float pitch = asin(max(-1.0f, min(1.0f,
                    2*(quatW*quatY - quatZ*quatX))));
float yaw   = atan2(2*(quatW*quatZ + quatX*quatY),
                    1 - 2*(quatY*quatY + quatZ*quatZ));
```

### Updated ImuStageData Struct

The `ImuStageData` struct in `mercury_shm.hpp` should reflect the reduced data set:

```cpp
struct ImuStageData {
    double imu_acc[3];       // accX, accY, accZ (from frames 0x514-0x515)
    double imu_ang_vel[3];   // gyroX, gyroY, gyroZ (from frames 0x515-0x516)
    double quat[4];          // quatW, quatX, quatY, quatZ (from frames 0x517-0x518)
    // Euler angles derived from quaternion — NOT from CAN frames
    double euler[3];         // roll, pitch, yaw (computed, not transmitted)
    uint64_t timestamp_ns;
    uint64_t sequence;
};
```

## Build & Run

```bash
# Build
g++ -O2 -std=c++20 -pthread -lrt -lm -o imu_simulator imu_simulator.cpp

# Run with defaults (500Hz, base ID 0x514, ports 8886→8887)
./imu_simulator

# Run alongside DamiaoSimulator for full system test
# Terminal 1: Motor simulator (left leg)
./damiao_simulator -mode motor -local 8886 -remote 8887

# Terminal 2: IMU simulator (shares remote port 8887 with motors)
./imu_simulator -local 8890 -remote 8887

# Run at reduced frequency for debugging
./imu_simulator -freq 100
```

## Key Differences from Full-Channel Version

| Aspect | Full (Original) | Reduced (This Version) |
|--------|:---:|:---:|
| CAN frames per cycle | 8 | **5** |
| Float values per cycle | 16 | **10** |
| CAN ID range | 0x514 – 0x51B | **0x514 – 0x518** |
| Channels transmitted | acc, gyro, mag, euler, quat | **acc, gyro, quat only** |
| Euler source | Direct from CAN (channels 38-40) [1] | **Derived from quaternion** |
| Magnetometer | Transmitted (channels 25-27) [1] | **Not available** |
| Cycle time budget | 8 × 250μs = 2000μs | **5 × 250μs = 1000μs** |
| Bandwidth per cycle | 8 × 13 = 104 bytes | **5 × 13 = 65 bytes** |
| SET_TRANSMIT_DATA bits [1] | 0, 2, 8, 11, 12 enabled | **0, 2, 11 enabled** |
    */