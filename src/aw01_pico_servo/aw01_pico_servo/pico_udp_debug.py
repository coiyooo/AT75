#!/usr/bin/env python3
import socket


def main():
    UDP_IP = '0.0.0.0'
    UDP_PORT = 5005

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((UDP_IP, UDP_PORT))

    print(f'Listening UDP on {UDP_IP}:{UDP_PORT}')

    while True:
        data, addr = sock.recvfrom(4096)
        print('from:', addr)
        print('raw bytes:', data)
        try:
            print('utf-8:', data.decode('utf-8'))
        except Exception as e:
            print('decode failed:', e)
        print('-' * 60)


if __name__ == '__main__':
    main()