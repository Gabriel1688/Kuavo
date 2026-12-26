#include "ImuReader.h"
#include "common/ThreadPolicy.h"
#include "common/Config.h"
#include "motor/SocketCanTransport.h"
#include "motor/UdpCanTransport.h"
#include "spdlog/spdlog.h"

#include <cerrno>
#include <cstring>
#include <sched.h>
#include <sys/epoll.h>
#include <unistd.h>
#include <vector>

namespace {
constexpr int kImuBusId = 2;  // log label only: buses 0 and 1 are the legs
}

ImuReader::ImuReader() = default;

ImuReader::~ImuReader() {
    shutdown();
}

std::unique_ptr<CanTransport> ImuReader::makeTransport() const {
    const auto &cfg = Config::instance().imu();
    if (cfg.transport == "socketcan") {
        std::vector<uint32_t> accept;
        for (int i = 0; i < m_numFrames; i++) {
            accept.push_back(m_baseId + static_cast<uint32_t>(i));
        }
        return std::make_unique<SocketCanTransport>(kImuBusId, cfg.interface, accept);
    }
    if (cfg.transport == "udp") {
        const std::string localIp = cfg.serverIp.empty() ? "127.0.0.1" : cfg.serverIp;
        // Receive-only: the bridge pushes frames to us, we never send to the IMU.
        return std::make_unique<UdpCanTransport>(kImuBusId, localIp, static_cast<uint16_t>(cfg.localPort),
                                                 "127.0.0.1", 0);
    }
    SPDLOG_ERROR("ImuReader: unknown transport '{}' (expected udp or socketcan)", cfg.transport);
    return nullptr;
}

void ImuReader::start() {
    const auto &cfg = Config::instance().imu();
    m_baseId = static_cast<uint32_t>(cfg.baseId);
    m_numFrames = cfg.numFrames;
    if (m_numFrames < 1 || m_numFrames > kMaxFrames) {
        SPDLOG_WARN("ImuReader: imu.num_frames {} out of range [1..{}], using 3", m_numFrames, kMaxFrames);
        m_numFrames = 3;
    }
    m_rateHz = cfg.rateHz > 0 ? cfg.rateHz : 500.0;
    if (cfg.accConvention == "gravity_vector") {
        m_accSign = -1.0;
    } else if (cfg.accConvention == "specific_force") {
        m_accSign = 1.0;
    } else {
        SPDLOG_WARN("ImuReader: imu.acc_convention '{}' unknown (gravity_vector or specific_force), using gravity_vector",
                    cfg.accConvention);
        m_accSign = -1.0;
    }
    SPDLOG_INFO("ImuReader: acceleration convention {} (acc sign {:+.0f}); staged imu_acc is specific force in g, +1 on z upright",
                cfg.accConvention, m_accSign);

    m_transport = makeTransport();
    if (!m_transport || !m_transport->open()) {
        SPDLOG_ERROR("ImuReader: transport not available; IMU data will be stale");
        m_transport.reset();
        return;
    }
    SPDLOG_INFO("ImuReader: CAN IDs 0x{:03X}..0x{:03X} ({} frames) at {} Hz on {}",
                m_baseId, m_baseId + static_cast<uint32_t>(m_numFrames) - 1, m_numFrames, m_rateHz,
                m_transport->name());

    m_shutdown = false;
    m_frameCount = 0;

    // Real-time thread, 128 KiB stack; scheduling from config (fallback SCHED_FIFO 80)
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setstacksize(&attr, 128 * 1024);
    m_threadCreated = (pthread_create(&m_threadId, &attr, threadEntry, this) == 0);
    pthread_attr_destroy(&attr);
    if (!m_threadCreated) {
        SPDLOG_ERROR("ImuReader: failed to create thread");
        m_transport->close();
        return;
    }
    pthread_setname_np(m_threadId, "imu-reader");

    rt::applyThreadConfig("imu-reader", rt::ThreadSpec{"fifo", 80, 0, {}}, m_threadId);
}

void ImuReader::shutdown() {
    m_shutdown = true;
    if (m_threadCreated) {
        void *res;
        pthread_join(m_threadId, &res);
        m_threadCreated = false;
    }
    if (m_transport) {
        m_transport->close();
    }
}

/*static*/
void *ImuReader::threadEntry(void *arg) {
    static_cast<ImuReader *>(arg)->run();
    return nullptr;
}

void ImuReader::run() {
    int epfd = epoll_create1(0);
    struct epoll_event ev{};
    ev.data.fd = m_transport->fd();
    ev.events = EPOLLIN;
    epoll_ctl(epfd, EPOLL_CTL_ADD, m_transport->fd(), &ev);

    SPDLOG_INFO("ImuReader: listening on {}", m_transport->name());

    static constexpr int kBatch = 16;
    CanMsg batch[kBatch];
    struct epoll_event events[1];
    const uint64_t reportEvery = static_cast<uint64_t>(m_rateHz * 5.0);  // one log line per 5 s

    while (!m_shutdown.load(std::memory_order_relaxed)) {
        int ready = epoll_wait(epfd, events, 1, 100 /* ms, lets shutdown() be noticed */);
        if (ready < 0) {
            if (errno == EINTR)
                continue;
            SPDLOG_ERROR("ImuReader: epoll_wait error: {}", strerror(errno));
            break;
        }
        if (ready == 0)
            continue;

        int n = m_transport->recv(batch, kBatch);
        for (int k = 0; k < n; k++) {
            const CanMsg &msg = batch[k];
            if (msg.is_error) {
                continue;  // bus state is the leg's concern on a shared channel
            }
            // Range filter: SocketCAN already filters in the kernel; the UDP
            // bridge delivers everything it sees.
            if (msg.id < m_baseId || msg.id >= m_baseId + static_cast<uint32_t>(m_numFrames)) {
                m_framesOutOfRange.fetch_add(1, std::memory_order_relaxed);
                continue;
            }
            m_framesReceived.fetch_add(1, std::memory_order_relaxed);
            const int offset = static_cast<int>(msg.id - m_baseId);

            // Frame layout is mirrored in tools/can_analysis/can_mcap/decoders.py (offline MCAP converter); change both.
            float f0, f1;
            std::memcpy(&f0, &msg.data[0], sizeof(float));
            std::memcpy(&f1, &msg.data[4], sizeof(float));

            // A new measurement cycle starts with the first frame of the sequence
            if (offset == 0) {
                m_frameCount = 0;
            }

            // Device channel order: gyroscope (3) then accelerometer (3). The gyro is right-handed body
            // rates in rad/s and is passed on as is; the acceleration is multiplied by m_accSign so the
            // staged value is specific force (+1 g on z upright), see the header and imu.acc_convention.
            switch (offset) {
            case 0:
                m_accumulator.imu_ang_vel[0] = static_cast<double>(f0);
                m_accumulator.imu_ang_vel[1] = static_cast<double>(f1);
                break;
            case 1:
                m_accumulator.imu_ang_vel[2] = static_cast<double>(f0);
                m_accumulator.imu_acc[0] = m_accSign * static_cast<double>(f1);
                break;
            case 2:
                m_accumulator.imu_acc[1] = m_accSign * static_cast<double>(f0);
                m_accumulator.imu_acc[2] = m_accSign * static_cast<double>(f1);
                break;
            default:
                // Additional frames (quaternion, Euler, magnetometer) are not
                // part of ImuStageData; the controller estimates orientation itself.
                break;
            }

            ++m_frameCount;
            SPDLOG_TRACE("ImuReader: CAN 0x{:03X} offset={} [{:.4f}, {:.4f}]", msg.id, offset, f0, f1);

            if (m_frameCount == m_numFrames) {
                m_accumulator.timestamp_ns = msg.rx_ns != 0 ? msg.rx_ns : mercury::get_monotonic_ns();
                m_accumulator.sequence = ++m_sequence;

                auto *stage = m_stage.load(std::memory_order_acquire);
                if (stage) {
                    stage->publish(m_accumulator);
                } else {
                    SPDLOG_TRACE("ImuReader: staging buffer not set, skipping publish");
                }
                m_frameCount = 0;

                const uint64_t cycles = m_cyclesPublished.fetch_add(1, std::memory_order_relaxed) + 1;
                if (reportEvery > 0 && (cycles % reportEvery) == 0) {
                    SPDLOG_INFO("[imu] {} frames={} cycles={} out_of_range={} rxdrop={}", m_transport->name(),
                                m_framesReceived.load(std::memory_order_relaxed), cycles,
                                m_framesOutOfRange.load(std::memory_order_relaxed), m_transport->rxDropped());
                }
            }
        }
    }

    ::close(epfd);
    SPDLOG_INFO("ImuReader: thread exiting");
}
