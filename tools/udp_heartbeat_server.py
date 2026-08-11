#!/usr/bin/env python3
"""UDP server bound to 192.168.4.100:8887.

Prints received packets in hex. If no packet arrives for 50 ms, sends a
heartbeat packet to 192.168.4.101:8886 and resumes waiting.
"""

import socket

LOCAL_HOST = "192.168.4.100"
LOCAL_PORT = 8887
REMOTE_HOST = "192.168.4.101"
REMOTE_PORT = 8886
RECV_TIMEOUT_S = 0.05  # 50 ms
HEX_DATA = "08 00 00 00 01 FF FF FF FF FF FF FF FC"


def main():
    data = bytes.fromhex(HEX_DATA)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    # Force the socket to strictly use the wired interface to prevent the OS
    # from routing outbound packets through the wrong interface (e.g. wlan0).
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_BINDTODEVICE, b"eth0")
    except PermissionError:
        print("Warning: Must run as sudo to force interface binding via SO_BINDTODEVICE!")

    sock.settimeout(RECV_TIMEOUT_S)
    try:
        sock.bind((LOCAL_HOST, LOCAL_PORT))
        print(f"UDP server listening on {LOCAL_HOST}:{LOCAL_PORT} ...")
        print(f"If idle for {RECV_TIMEOUT_S * 1000:.0f} ms, sending to {REMOTE_HOST}:{REMOTE_PORT}")

        while True:
            try:
                rx_data, addr = sock.recvfrom(2048)
                print(f"[{addr[0]}:{addr[1]}] received {len(rx_data)} bytes:")
                print("  " + rx_data.hex())
            except socket.timeout:
                print(f"No packet for {RECV_TIMEOUT_S * 1000:.0f} ms; sending {len(data)} bytes to {REMOTE_HOST}:{REMOTE_PORT}:")
                print("  " + data.hex())
                sock.sendto(data, (REMOTE_HOST, REMOTE_PORT))
            except KeyboardInterrupt:
                break
    except OSError as e:
        print(f"Socket error: {e}")
    finally:
        sock.close()
        print("\nServer stopped.")


if __name__ == "__main__":
    main()
