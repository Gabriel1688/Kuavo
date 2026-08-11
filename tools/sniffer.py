#!/usr/bin/env python3
import socket
import struct


def main():
    # Create a raw socket to capture ALL incoming/outgoing Ethernet frames
    try:
        raw_sock = socket.socket(socket.AF_PACKET, socket.SOCK_RAW, socket.htons(3))
        raw_sock.bind(("eth0", 0))
        print("Raw Sniffer active on eth0. Watching for UDP 8886/8887...")
    except PermissionError:
        print("Error: Must run as sudo to use raw sockets!")
        return

    while True:
        packet, _ = raw_sock.recvfrom(65565)

        # Parse Ethernet Header (14 bytes)
        eth_header = packet[:14]
        eth = struct.unpack('!6s6sH', eth_header)
        eth_protocol = socket.ntohs(eth[2])

        # IP Protocol = 8 (IPv4)
        if eth_protocol == 8:
            # Parse IP Header (Next 20 bytes)
            ip_header = packet[14:34]
            iph = struct.unpack('!BBHHHBBH4s4s', ip_header)
            protocol = iph[6]

            # UDP Protocol = 17
            if protocol == 17:
                # Parse UDP Header (Next 8 bytes)
                u = packet[34:42]
                udph = struct.unpack('!HHHH', u)
                src_port = udph[0]
                dest_port = udph[1]

                if src_port in [8886, 8887] or dest_port in [8886, 8887]:
                    src_ip = socket.inet_ntoa(iph[8])
                    dest_ip = socket.inet_ntoa(iph[9])
                    payload = packet[42:]

                    print(f"\n[WIRE EVENT] {src_ip}:{src_port} -> {dest_ip}:{dest_port}")
                    print(f"Payload (Hex): {payload.hex()}")


if __name__ == "__main__":
    main()
