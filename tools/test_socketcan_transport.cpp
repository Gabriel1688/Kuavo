/**
 * @file test_socketcan_transport.cpp
 * @brief Hardware-free check of SocketCanTransport on virtual CAN interfaces:
 *        classic sections on the IMU bus (argv[2], default can1, MTU 16) and
 *        CAN FD sections on the motor bus (argv[1], default can0, MTU 72).
 *
 *   sudo modprobe vcan && sudo ip link add can0 type vcan && sudo ip link set up can0
 *   ./test_socketcan_transport [can0]    (vcan named like the HAT channel)
 *
 * Opens two transports on the same interface: "motor" with a CAN_RAW_FILTER
 * for the reply IDs of devices 1..6 plus 0x7FF (exactly what CanBus 0 uses),
 * and "sniffer" that accepts everything. Checks:
 *   1. a frame sent by one side arrives at the other, with the right ID/payload
 *   2. the filter passes 0x11 and 0x7FF and blocks 0x515 (IMU on a shared bus)
 *   3. receive timestamps are CLOCK_MONOTONIC and monotonic across frames
 *   4. 2400 frames (one leg-second of traffic) all arrive, in order, while the
 *      receiver drains between 5 ms chunks as the RX thread does
 *   5. a synthetic error frame is reported as CanMsg::is_error (informational on vcan)
 *   6. a receiver that never drains loses frames and the kernel drop count is exposed
 * Exit code 0 on success, 1 on any failed check.
 */

#include "../include/mercury_shm.h"
#include "motor/SocketCanTransport.h"

#include <cstdio>
#include <cstring>
#include <linux/can.h>
#include <linux/can/error.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <string>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <vector>

static int g_failures = 0;

static void check(bool ok, const char *what) {
    printf("  [%s] %s\n", ok ? "PASS" : "FAIL", what);
    if (!ok) g_failures++;
}

// Wait up to timeout_ms for frames on t; returns the count received into out.
static int waitRecv(SocketCanTransport &t, CanMsg *out, int max, int timeout_ms) {
    struct pollfd pfd{t.fd(), POLLIN, 0};
    int total = 0;
    uint64_t deadline = mercury::get_monotonic_ns() + static_cast<uint64_t>(timeout_ms) * 1'000'000ULL;
    while (total < max) {
        uint64_t now = mercury::get_monotonic_ns();
        if (now >= deadline) break;
        int remaining = static_cast<int>((deadline - now) / 1'000'000ULL) + 1;
        if (poll(&pfd, 1, remaining) <= 0) break;
        int n = t.recv(out + total, max - total);
        if (n < 0) break;
        total += n;
        if (total > 0 && max == 1) break;
    }
    return total;
}

static CanMsg mk(uint32_t id, uint8_t b0) {
    CanMsg m;
    m.id = id;
    m.len = 8;
    for (int i = 0; i < 8; i++) m.data[i] = static_cast<uint8_t>(b0 + i);
    return m;
}

static int ifaceMtu(const std::string &ifname) {
    int fd = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (fd < 0) return -1;
    struct ifreq ifr{};
    std::strncpy(ifr.ifr_name, ifname.c_str(), IFNAMSIZ - 1);
    int mtu = ioctl(fd, SIOCGIFMTU, &ifr) == 0 ? ifr.ifr_mtu : -1;
    ::close(fd);
    return mtu;
}

int main(int argc, char **argv) {
    // argv[1]: the CAN FD motor bus (MTU 72), argv[2]: the classic IMU bus (MTU 16).
    const std::string fdIf = argc > 1 ? argv[1] : "can0";
    const std::string ifname = argc > 2 ? argv[2] : "can1";
    printf("SocketCanTransport test: classic sections on %s (mtu %d), FD sections on %s (mtu %d)\n",
           ifname.c_str(), ifaceMtu(ifname), fdIf.c_str(), ifaceMtu(fdIf));

    // Motor-side filter as CanBus 0 would configure it: replies of devices 1..6 and 0x7FF.
    std::vector<uint32_t> motorAccept = {0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x7FF};
    SocketCanTransport motor(0, ifname, motorAccept);
    SocketCanTransport sniffer(9, ifname, {});
    if (!motor.open() || !sniffer.open()) {
        printf("cannot open %s; create it with: ip link add %s type vcan && ip link set up %s\n",
               ifname.c_str(), ifname.c_str(), ifname.c_str());
        return 1;
    }

    CanMsg rx[64];

    // 1. motor -> sniffer, exact ID and payload
    printf("1. round trip\n");
    check(motor.send(mk(0x01, 0x10)), "send 0x01 from motor side");
    int n = waitRecv(sniffer, rx, 1, 200);
    check(n == 1 && rx[0].id == 0x01 && rx[0].len == 8 && rx[0].data[7] == 0x17, "sniffer received 0x01 with payload");
    check(waitRecv(motor, rx, 1, 100) == 0, "motor side does not receive its own frame");

    // 2. filter
    printf("2. CAN_RAW_FILTER\n");
    check(sniffer.send(mk(0x11, 0x20)), "send 0x11 (motor 1 reply)");
    n = waitRecv(motor, rx, 1, 200);
    check(n == 1 && rx[0].id == 0x11, "0x11 passes the motor filter");
    check(sniffer.send(mk(0x7FF, 0x30)), "send 0x7FF (parameter response)");
    n = waitRecv(motor, rx, 1, 200);
    check(n == 1 && rx[0].id == 0x7FF, "0x7FF passes the motor filter");
    check(sniffer.send(mk(0x515, 0x40)), "send 0x515 (IMU frame on the shared bus)");
    n = waitRecv(motor, rx, 1, 150);
    check(n == 0, "0x515 is blocked by the motor filter");

    // 3. timestamps
    printf("3. timestamps\n");
    uint64_t before = mercury::get_monotonic_ns();
    sniffer.send(mk(0x12, 0x50));
    n = waitRecv(motor, rx, 1, 200);
    uint64_t after = mercury::get_monotonic_ns();
    check(n == 1 && rx[0].rx_ns >= before - 50'000'000ULL && rx[0].rx_ns <= after + 50'000'000ULL,
          "rx_ns is on the CLOCK_MONOTONIC timeline (within 50 ms of send/recv)");

    // 4. burst: one second of one leg's feedback, sent in 120-frame chunks (one
    //    5 ms cycle of both legs) with the receiver draining in between, as the
    //    RX thread does. A receiver that never reads overflows the socket
    //    buffer after a few hundred frames by design.
    printf("4. burst of 2400 frames\n");
    const int kBurst = 2400;
    int sent = 0, got = 0, expect = 0;
    bool ordered = true, tsMonotonic = true;
    uint64_t lastTs = 0;
    auto drain = [&](int timeout_ms) {
        int k;
        while (got < kBurst && (k = waitRecv(motor, rx, 64, timeout_ms)) > 0) {
            for (int i = 0; i < k; i++) {
                int seq = rx[i].data[0] + (rx[i].data[1] << 8);
                if (seq != expect) ordered = false;
                expect = seq + 1;
                if (rx[i].rx_ns < lastTs) tsMonotonic = false;
                lastTs = rx[i].rx_ns;
            }
            got += k;
        }
    };
    for (int i = 0; i < kBurst; i++) {
        CanMsg m = mk(0x11 + (i % 6), static_cast<uint8_t>(i));
        m.data[0] = static_cast<uint8_t>(i & 0xFF);
        m.data[1] = static_cast<uint8_t>((i >> 8) & 0xFF);
        // vcan has no txqueue; a real interface may return ENOBUFS when saturated: retry briefly.
        int tries = 0;
        while (!sniffer.send(m) && tries++ < 1000) usleep(100);
        if (tries <= 1000) sent++;
        if ((i % 120) == 119) drain(5);
    }
    drain(500);
    printf("     sent=%d received=%d\n", sent, got);
    check(sent == kBurst, "all 2400 frames accepted by the kernel");
    check(got == kBurst, "all 2400 frames received through the filter");
    check(ordered, "frames arrived in order");
    check(tsMonotonic, "receive timestamps never go backwards");

    // 5. synthetic error frame (vcan loops it back to the error-filtered socket)
    printf("5. error frame\n");
    {
        int raw = socket(PF_CAN, SOCK_RAW, CAN_RAW);
        struct ifreq ifr{};
        strncpy(ifr.ifr_name, ifname.c_str(), IFNAMSIZ - 1);
        ioctl(raw, SIOCGIFINDEX, &ifr);
        struct sockaddr_can addr{};
        addr.can_family = AF_CAN;
        addr.can_ifindex = ifr.ifr_ifindex;
        bind(raw, reinterpret_cast<sockaddr *>(&addr), sizeof(addr));
        struct can_frame ef{};
        ef.can_id = CAN_ERR_FLAG | CAN_ERR_BUSOFF;
        ef.len = CAN_ERR_DLC;
        ssize_t w = write(raw, &ef, sizeof(ef));
        close(raw);
        n = waitRecv(motor, rx, 4, 200);
        bool seen = false;
        for (int i = 0; i < n; i++) seen = seen || (rx[i].is_error && (rx[i].id & CAN_ERR_BUSOFF));
        printf("     write=%zd received=%d error_seen=%d (informational: vcan may not loop back error frames)\n", w, n, seen);
    }

    // 6. drop visibility: a receiver that never drains must report kernel drops
    printf("6. receive-queue overflow is counted\n");
    {
        SocketCanTransport lazy(8, ifname, {0x21});
        check(lazy.open(), "open a third transport accepting only 0x21");
        const int kFlood = 1000;  // well above the ~240 frames the default 208 KiB queue holds
        for (int i = 0; i < kFlood; i++) {
            int tries = 0;
            while (!sniffer.send(mk(0x21, static_cast<uint8_t>(i))) && tries++ < 1000) usleep(100);
        }
        usleep(50 * 1000);
        int lazyGot = 0, k;
        while ((k = waitRecv(lazy, rx, 64, 100)) > 0) lazyGot += k;
        // The kernel attaches the drop count to the next frame it manages to queue,
        // so one more frame after draining carries the total for the flood.
        sniffer.send(mk(0x21, 0xEE));
        k = waitRecv(lazy, rx, 1, 200);
        const int accounted = lazyGot + (k > 0 ? 1 : 0);
        printf("     flooded=%d received=%d kernel_dropped=%llu\n", kFlood, lazyGot,
               static_cast<unsigned long long>(lazy.rxDropped()));
        check(lazyGot < kFlood, "a receiver that does not drain loses frames (queue bounded by design)");
        check(lazy.rxDropped() > 0, "the kernel drop count is reported through rxDropped()");
        check(accounted + static_cast<int>(lazy.rxDropped()) == kFlood + 1, "received + dropped accounts for every frame");
        lazy.close();
    }

    motor.close();
    sniffer.close();

    printf("7. CAN FD mode on %s\n", fdIf.c_str());
    if (ifaceMtu(fdIf) != CANFD_MTU) {
        printf("     SKIP: %s has MTU %d, not %d (vcan-interfaces.service sets the FD motor bus to mtu 72)\n",
               fdIf.c_str(), ifaceMtu(fdIf), CANFD_MTU);
        g_failures++;
    } else {
        SocketCanTransport fdMotor(0, fdIf, motorAccept, true);
        SocketCanTransport fdSniffer(9, fdIf, {}, true);
        SocketCanTransport classicOnFd(8, fdIf, {}, false);
        check(fdMotor.open() && fdMotor.isFd(), "FD motor transport opens on the FD bus");
        check(fdSniffer.open(), "FD sniffer opens");
        check(classicOnFd.open(), "a classic-mode transport also opens on the FD bus");
        check(fdMotor.send(mk(0x05, 0x50)), "FD send of a command frame");
        int n = waitRecv(fdSniffer, rx, 1, 200);
        check(n == 1 && rx[0].id == 0x05 && rx[0].len == 8 && rx[0].data[7] == 0x57,
              "FD sniffer receives the FD frame with an 8-byte payload");
        check(waitRecv(classicOnFd, rx, 1, 100) == 0,
              "a classic socket on the FD bus does not see FD frames (devices must follow the MTU)");
        check(fdSniffer.send(mk(0x15, 0x60)), "FD send of a reply frame");
        n = waitRecv(fdMotor, rx, 1, 200);
        check(n == 1 && rx[0].id == 0x15 && rx[0].len == 8, "FD motor side receives the reply through its filter");
        check(fdSniffer.send(mk(0x515, 0x70)), "FD send of a stray IMU id");
        check(waitRecv(fdMotor, rx, 1, 100) == 0, "0x515 is blocked by the motor filter in FD mode too");
        // 100 ticks of 20 command frames each (10 motors, two bursts), the far
        // side draining between ticks as the devices do.
        const int kFdBurst = 2000;
        int sent = 0, got = 0;
        auto drainFd = [&](int timeout_ms) {
            int k;
            while (got < kFdBurst && (k = waitRecv(fdSniffer, rx, 64, timeout_ms)) > 0) got += k;
        };
        for (int i = 0; i < kFdBurst; i++) {
            int tries = 0;
            CanMsg m = mk(0x01 + (i % 10), static_cast<uint8_t>(i));
            while (!fdMotor.send(m) && tries++ < 1000) usleep(100);
            if (tries <= 1000) sent++;
            if ((i % 20) == 19) drainFd(5);
        }
        drainFd(500);
        printf("     burst: sent %d, received %d, dropped %lu, long frames truncated %lu\n",
               sent, got, fdSniffer.rxDropped(), fdSniffer.longFrames());
        check(sent == kFdBurst, "2000 FD frames accepted by the kernel");
        check(got == kFdBurst, "2000 FD frames received");
        check(fdSniffer.longFrames() == 0, "no FD payload longer than 8 bytes seen");
        fdMotor.close();
        fdSniffer.close();
        classicOnFd.close();
    }

    printf("8. FD mode refused on the classic bus %s\n", ifname.c_str());
    if (ifaceMtu(ifname) == CANFD_MTU) {
        printf("     SKIP: %s has MTU 72; the check needs a 16-byte MTU interface (ip link set %s mtu 16)\n",
               ifname.c_str(), ifname.c_str());
        g_failures++;
    } else {
        SocketCanTransport bad(5, ifname, {}, true);
        check(!bad.open(), "opening an FD transport on a 16-byte MTU interface fails");
    }

    printf("%s (%d failure%s)\n", g_failures == 0 ? "ALL PASSED" : "FAILED", g_failures, g_failures == 1 ? "" : "s");
    return g_failures == 0 ? 0 : 1;
}
