import socket
import sys
import time


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('-')]
    ip = args[0] if args else '10.1.1.130'
    try:
        s = socket.create_connection((ip, 20108), timeout=5)
        s.sendall(bytes([0xA5, 0x40]))
        time.sleep(0.5)
        s.close()
        print(f'Lidar zresetowany ({ip}), sllidar wystartuje za kilka sekund')
    except OSError as e:
        print(f'Brak polaczenia z ESP32 ({ip}): {e}')
