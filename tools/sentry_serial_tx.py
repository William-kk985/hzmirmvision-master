#!/usr/bin/env python3
"""
Sentry Serial Communication Test Tool
Protocol: Frame head "SP" (0x53 0x50), Frame tail (0xBB 0x66)

Usage:
    python tools/sentry_serial_test.py [COM_PORT]
    python tools/sentry_serial_test.py COM3
    python tools/sentry_serial_test.py /dev/ttyUSB0
"""

import struct
import time
import sys
import serial
import serial.tools.list_ports

# Frame constants
FRAME_HEAD = b'\x53\x50'  # "SP"
FRAME_TAIL = b'\xBB\x66'

# Packet sizes
VISION_TO_SENTRY_SIZE = 45  # 2+1+4*9+2 = 45 bytes
SENTRY_TO_VISION_SIZE = 47  # 2+1+4*8+2+2+2 = 47 bytes


def list_ports():
    """List available serial ports."""
    ports = serial.tools.list_ports.comports()
    if not ports:
        print("No serial ports found.")
        return []
    print("Available serial ports:")
    for port in ports:
        print(f"  {port.device} - {port.description}")
    return ports


def pack_vision_to_sentry(mode: int, yaw: float, yaw_vel: float, yaw_acc: float,
                          pitch: float, pitch_vel: float, pitch_acc: float,
                          nav_x: float = 0, nav_y: float = 0, nav_w: float = 0) -> bytes:
    """
    Pack VisionToSentryPacket (45 bytes)
    
    Structure:
        head[2]     : "SP" (0x53 0x50)
        mode        : uint8  (0: no control, 1: control no fire, 2: control and fire)
        yaw         : float  (rad)
        yaw_vel     : float  (rad/s)
        yaw_acc     : float  (rad/s^2)
        pitch       : float  (rad)
        pitch_vel   : float  (rad/s)
        pitch_acc   : float  (rad/s^2)
        nav_x       : float  (m)
        nav_y       : float  (m)
        nav_w       : float  (rad)
        tail[2]     : 0xBB 0x66
    """
    data = struct.pack('<2sB9f2s',
                       FRAME_HEAD,
                       mode,
                       yaw, yaw_vel, yaw_acc,
                       pitch, pitch_vel, pitch_acc,
                       nav_x, nav_y, nav_w,
                       FRAME_TAIL)
    return data


def unpack_sentry_to_vision(data: bytes) -> dict:
    """
    Unpack SentryToVisionPacket (47 bytes)
    
    Structure:
        head[2]       : "SP" (0x53 0x50)
        mode          : uint8  (0: idle, 1: auto_aim, 2: small_buff, 3: big_buff)
        q[4]          : float[4] (quaternion wxyz)
        yaw           : float  (rad)
        yaw_vel       : float  (rad/s)
        pitch         : float  (rad)
        pitch_vel     : float  (rad/s)
        bullet_speed  : float  (m/s)
        bullet_count  : uint16
        health        : uint16
        tail[2]       : 0xBB 0x66
    """
    if len(data) != SENTRY_TO_VISION_SIZE:
        return None
    
    unpacked = struct.unpack('<2sB8f2H2s', data)
    
    return {
        'head': unpacked[0],
        'mode': unpacked[1],
        'q_w': unpacked[2],
        'q_x': unpacked[3],
        'q_y': unpacked[4],
        'q_z': unpacked[5],
        'yaw': unpacked[6],
        'yaw_vel': unpacked[7],
        'pitch': unpacked[8],
        'pitch_vel': unpacked[9],
        'bullet_speed': unpacked[10],
        'bullet_count': unpacked[11],
        'health': unpacked[12],
        'tail': unpacked[13]
    }


def print_rx_packet(pkt: dict):
    """Print received packet info."""
    mode_names = {0: 'IDLE', 1: 'AUTO_AIM', 2: 'SMALL_BUFF', 3: 'BIG_BUFF'}
    mode_str = mode_names.get(pkt['mode'], 'UNKNOWN')
    
    print("=== Sentry RX Packet ===")
    print(f"  Mode: {pkt['mode']} ({mode_str})")
    print(f"  Quaternion: w={pkt['q_w']:.4f} x={pkt['q_x']:.4f} y={pkt['q_y']:.4f} z={pkt['q_z']:.4f}")
    print(f"  Yaw: {pkt['yaw']:.3f} rad ({pkt['yaw'] * 57.3:.2f} deg), vel={pkt['yaw_vel']:.3f} rad/s")
    print(f"  Pitch: {pkt['pitch']:.3f} rad ({pkt['pitch'] * 57.3:.2f} deg), vel={pkt['pitch_vel']:.3f} rad/s")
    print(f"  Bullet: speed={pkt['bullet_speed']:.1f} m/s, count={pkt['bullet_count']}")
    print(f"  Health: {pkt['health']} HP")


def print_tx_packet(data: bytes):
    """Print transmitted packet as hex."""
    hex_str = ' '.join(f'{b:02X}' for b in data)
    print(f"TX ({len(data)} bytes): {hex_str}")


class SentrySerial:
    """Sentry serial communication class."""
    
    def __init__(self, port: str, baudrate: int = 115200):
        self.port = port
        self.baudrate = baudrate
        self.ser = None
        
    def open(self):
        """Open serial port."""
        try:
            self.ser = serial.Serial(self.port, self.baudrate, timeout=0.1)
            print(f"[SentrySerial] Opened {self.port} @ {self.baudrate}")
            return True
        except Exception as e:
            print(f"[SentrySerial] Failed to open {self.port}: {e}")
            return False
    
    def close(self):
        """Close serial port."""
        if self.ser and self.ser.is_open:
            self.ser.close()
            print(f"[SentrySerial] Closed {self.port}")
    
    def send(self, mode: int, yaw: float, pitch: float,
             yaw_vel: float = 0, yaw_acc: float = 0,
             pitch_vel: float = 0, pitch_acc: float = 0,
             nav_x: float = 0, nav_y: float = 0, nav_w: float = 0):
        """Send VisionToSentry packet."""
        if not self.ser or not self.ser.is_open:
            return False
        
        data = pack_vision_to_sentry(mode, yaw, yaw_vel, yaw_acc,
                                     pitch, pitch_vel, pitch_acc,
                                     nav_x, nav_y, nav_w)
        self.ser.write(data)
        print_tx_packet(data)
        return True
    
    def receive(self) -> dict:
        """Receive SentryToVision packet."""
        if not self.ser or not self.ser.is_open:
            return None
        
        # Look for frame header
        while True:
            byte = self.ser.read(1)
            if not byte:
                return None
            if byte[0] == FRAME_HEAD[0]:
                byte2 = self.ser.read(1)
                if byte2 and byte2[0] == FRAME_HEAD[1]:
                    break
        
        # Read rest of packet
        rest = self.ser.read(SENTRY_TO_VISION_SIZE - 2)
        if len(rest) != SENTRY_TO_VISION_SIZE - 2:
            return None
        
        data = FRAME_HEAD + rest
        
        # Verify frame tail
        if data[-2:] != FRAME_TAIL:
            print(f"[SentrySerial] Invalid tail: {data[-2:].hex()}")
            return None
        
        return unpack_sentry_to_vision(data)


def main():
    # Get port from command line or use default
    if len(sys.argv) > 1:
        port = sys.argv[1]
    else:
        ports = list_ports()
        if not ports:
            return
        port = ports[0].device
        print(f"\nUsing first available port: {port}")
    
    # Create serial connection
    sentry = SentrySerial(port)
    if not sentry.open():
        return
    
    try:
        print("\n=== Sentry Serial Test ===")
        print("Commands:")
        print("  s - Send test packet (mode=1, yaw=0.5, pitch=0.2)")
        print("  f - Send fire packet (mode=2, yaw=0.5, pitch=0.2)")
        print("  r - Receive and print packet")
        print("  l - Loop receive (Ctrl+C to stop)")
        print("  q - Quit")
        print()
        
        while True:
            cmd = input("Enter command: ").strip().lower()
            
            if cmd == 'q':
                break
            elif cmd == 's':
                sentry.send(mode=1, yaw=0.5, pitch=0.2)
            elif cmd == 'f':
                sentry.send(mode=2, yaw=0.5, pitch=0.2)
            elif cmd == 'r':
                pkt = sentry.receive()
                if pkt:
                    print_rx_packet(pkt)
                else:
                    print("No packet received")
            elif cmd == 'l':
                print("Receiving... (Ctrl+C to stop)")
                try:
                    while True:
                        pkt = sentry.receive()
                        if pkt:
                            print_rx_packet(pkt)
                        time.sleep(0.01)
                except KeyboardInterrupt:
                    print("\nStopped")
            else:
                print("Unknown command")
    
    finally:
        sentry.close()


if __name__ == "__main__":
    main()
