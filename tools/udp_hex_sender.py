#!/usr/bin/env python3
"""UDP sender that sends hex data from 192.168.4.100:8887 to 192.168.4.101:8886."""

import socket
import time

LOCAL_HOST = "192.168.4.100"
LOCAL_PORT = 8887
REMOTE_HOST = "192.168.4.101"
REMOTE_PORT = 8886
HEX_DATA = "08 00 00 00 01 FF FF FF FF FF FF FF FC"
REPEAT_COUNT = 100
INTERVAL = 1.0  # seconds


def main():
    data = bytes.fromhex(HEX_DATA)
    print(f"Content to send ({len(data)} bytes):")
    print("  " + data.hex())

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind((LOCAL_HOST, LOCAL_PORT))
        for i in range(REPEAT_COUNT):
            sock.sendto(data, (REMOTE_HOST, REMOTE_PORT))
            print(f"[{i + 1}/{REPEAT_COUNT}] Sent from {LOCAL_HOST}:{LOCAL_PORT} to {REMOTE_HOST}:{REMOTE_PORT}")
            if i < REPEAT_COUNT - 1:
                time.sleep(INTERVAL)
    except KeyboardInterrupt:
        print("\nStopped by user.")
    except OSError as e:
        print(f"Failed to send: {e}")
    finally:
        sock.close()


if __name__ == "__main__":
    main()
