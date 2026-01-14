#!/usr/bin/env python3
"""
Sentry Serial Receiver - Parse and display incoming packets

Protocol: 
    Frame head: "SP" (0x53 0x50)
    Frame tail: 0xBB 0x66

SentryToVisionPacket (46 bytes):
    Offset  Field           Type    Description
    ──────────────────────────────────────────────────
    0x00    head[0]         uint8   'S' (0x53)
    0x01    head[1]         uint8   'P' (0x50)
    0x02    mode            uint8   0:idle, 1:auto_aim, 2:small_buff, 3:big_buff
    0x03    q[0] (w)        float   quaternion w
    0x07    q[1] (x)        float   quaternion x
    0x0B    q[2] (y)        float   quaternion y
    0x0F    q[3] (z)        float   quaternion z
    0x13    yaw             float   gimbal yaw (rad)
    0x17    yaw_vel         float   yaw velocity (rad/s)
    0x1B    pitch           float   gimbal pitch (rad)
    0x1F    pitch_vel       float   pitch velocity (rad/s)
    0x23    bullet_speed    float   bullet speed (m/s)
    0x27    bullet_count    uint16  bullet counter
    0x29    health          uint16  robot HP
    0x2B    game_state      uint8   0:game_end, 1:game_start
    0x2C    tail[0]         uint8   0xBB
    0x2D    tail[1]         uint8   0x66
    ──────────────────────────────────────────────────
    Total: 47 bytes

Usage:
    python tools/sentry_receiver.py [COM_PORT]
    python tools/sentry_receiver.py COM3
    python tools/sentry_receiver.py /dev/ttyUSB0
"""

import struct
import time
import sys
import serial
import serial.tools.list_ports
from datetime import datetime

# Frame constants
FRAME_HEAD = b'\x53\x50'  # "SP"
FRAME_TAIL = b'\xBB\x66'

# Packet size: 2+1+16+4+4+4+4+4+2+2+1+2 = 46 bytes
SENTRY_TO_VISION_SIZE = 46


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


def unpack_sentry_to_vision(data: bytes) -> dict:
    """
    Unpack SentryToVisionPacket (46 bytes)
    
    Structure:
        head[2]       : 2 bytes  "SP"
        mode          : 1 byte
        q[4]          : 16 bytes (4 floats)
        yaw           : 4 bytes
        yaw_vel       : 4 bytes
        pitch         : 4 bytes
        pitch_vel     : 4 bytes
        bullet_speed  : 4 bytes
        bullet_count  : 2 bytes
        health        : 2 bytes
        game_state    : 1 byte
        tail[2]       : 2 bytes  0xBB 0x66
        Total: 46 bytes
    
    Format string: <2sB9fHHB2s
    """
    if len(data) != SENTRY_TO_VISION_SIZE:
        print(f"[Error] Expected {SENTRY_TO_VISION_SIZE} bytes, got {len(data)}")
        return None
    
    try:
        # <2sB9fHHB2s = 2+1+36+2+2+1+2 = 46 bytes
        unpacked = struct.unpack('<2sB9fHHB2s', data)
        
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
            'game_state': unpacked[13],
            'tail': unpacked[14]
        }
    except struct.error as e:
        print(f"[Error] Unpack failed: {e}")
        return None


def parse_hex_string(hex_str: str) -> dict:
    """Parse a hex string directly (for testing)."""
    # Remove spaces and convert to bytes
    hex_str = hex_str.replace(' ', '')
    data = bytes.fromhex(hex_str)
    print(f"Parsed {len(data)} bytes from hex string")
    return unpack_sentry_to_vision(data)


def print_packet(pkt: dict, packet_num: int = 0):
    """Print received packet in formatted style."""
    mode_names = {0: 'IDLE', 1: 'AUTO_AIM', 2: 'SMALL_BUFF', 3: 'BIG_BUFF'}
    game_state_names = {0: 'GAME_END', 1: 'GAME_START'}
    
    mode_str = mode_names.get(pkt['mode'], 'UNKNOWN')
    game_str = game_state_names.get(pkt['game_state'], 'UNKNOWN')
    
    timestamp = datetime.now().strftime('%H:%M:%S.%f')[:-3]
    
    print(f"\n{'='*60}")
    print(f"[{timestamp}] Packet #{packet_num}")
    print(f"{'='*60}")
    print(f"┌─────────────────────────────────────────────────────────┐")
    print(f"│ Mode        : {pkt['mode']} ({mode_str})")
    print(f"│ Game State  : {pkt['game_state']} ({game_str})")
    print(f"├─────────────────────────────────────────────────────────┤")
    print(f"│ Quaternion  : w={pkt['q_w']:+.4f}  x={pkt['q_x']:+.4f}")
    print(f"│             : y={pkt['q_y']:+.4f}  z={pkt['q_z']:+.4f}")
    print(f"├─────────────────────────────────────────────────────────┤")
    print(f"│ Yaw         : {pkt['yaw']:+.4f} rad ({pkt['yaw']*57.3:+.2f}°)")
    print(f"│ Yaw Vel     : {pkt['yaw_vel']:+.4f} rad/s")
    print(f"│ Pitch       : {pkt['pitch']:+.4f} rad ({pkt['pitch']*57.3:+.2f}°)")
    print(f"│ Pitch Vel   : {pkt['pitch_vel']:+.4f} rad/s")
    print(f"├─────────────────────────────────────────────────────────┤")
    print(f"│ Bullet Speed: {pkt['bullet_speed']:.1f} m/s")
    print(f"│ Bullet Count: {pkt['bullet_count']}")
    print(f"│ Health      : {pkt['health']} HP")
    print(f"└─────────────────────────────────────────────────────────┘")
    
    # Game state alert
    if pkt['game_state'] == 0:
        print(f"  ⚠️  GAME END - Match finished!")
    elif pkt['game_state'] == 1:
        print(f"  ✅ GAME START - Match in progress")


def print_hex(data: bytes):
    """Print data as hex string."""
    hex_str = ' '.join(f'{b:02X}' for b in data)
    print(f"RAW ({len(data)} bytes): {hex_str}")


class SentryReceiver:
    """Sentry serial receiver class."""
    
    def __init__(self, port: str, baudrate: int = 115200):
        self.port = port
        self.baudrate = baudrate
        self.ser = None
        self.packet_count = 0
        
    def open(self):
        """Open serial port."""
        try:
            self.ser = serial.Serial(self.port, self.baudrate, timeout=0.1)
            print(f"[SentryReceiver] Opened {self.port} @ {self.baudrate} baud")
            return True
        except Exception as e:
            print(f"[SentryReceiver] Failed to open {self.port}: {e}")
            return False
    
    def close(self):
        """Close serial port."""
        if self.ser and self.ser.is_open:
            self.ser.close()
            print(f"[SentryReceiver] Closed {self.port}")
    
    def receive_one(self, show_hex: bool = False) -> dict:
        """Receive one packet."""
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
            print(f"[SentryReceiver] Incomplete packet: got {len(rest)+2} bytes, expected {SENTRY_TO_VISION_SIZE}")
            return None
        
        data = FRAME_HEAD + rest
        
        # Show raw hex if requested
        if show_hex:
            print_hex(data)
        
        # Verify frame tail
        if data[-2:] != FRAME_TAIL:
            print(f"[SentryReceiver] Invalid tail: {data[-2:].hex().upper()}, expected BB66")
            return None
        
        pkt = unpack_sentry_to_vision(data)
        if pkt:
            self.packet_count += 1
        return pkt
    
    def run_loop(self, show_hex: bool = False):
        """Run continuous receive loop."""
        print("\n" + "="*60)
        print("  SENTRY SERIAL RECEIVER")
        print("  Press Ctrl+C to stop")
        print("="*60)
        
        try:
            while True:
                pkt = self.receive_one(show_hex)
                if pkt:
                    print_packet(pkt, self.packet_count)
                time.sleep(0.001)
        except KeyboardInterrupt:
            print(f"\n\nStopped. Total packets received: {self.packet_count}")


def test_parse():
    """Test parsing with the example hex string."""
    hex_str = "53 50 01 F4 FD 34 3F 00 00 00 00 F4 FD 34 3F 00 00 00 00 C3 F5 C8 3F 00 00 00 3F CD CC CC 3D 0A D7 A3 3C 00 00 CC 41 96 00 64 00 01 BB 66"
    print(f"Testing with hex string:")
    print(f"  {hex_str}")
    print()
    
    pkt = parse_hex_string(hex_str)
    if pkt:
        print_packet(pkt)
    else:
        print("Failed to parse packet")


def main():
    # Check for test mode
    if len(sys.argv) > 1 and sys.argv[1] == '--test':
        test_parse()
        return
    
    # Get port from command line or list available
    if len(sys.argv) > 1 and not sys.argv[1].startswith('-'):
        port = sys.argv[1]
    else:
        ports = list_ports()
        if not ports:
            print("\nUsage: python sentry_receiver.py <COM_PORT>")
            print("       python sentry_receiver.py --test  (test with example data)")
            print("Example: python sentry_receiver.py COM3")
            return
        port = ports[0].device
        print(f"\nUsing first available port: {port}")
    
    # Check for hex flag
    show_hex = '--hex' in sys.argv or '-x' in sys.argv
    
    # Create receiver
    receiver = SentryReceiver(port)
    if not receiver.open():
        return
    
    try:
        receiver.run_loop(show_hex)
    finally:
        receiver.close()


if __name__ == "__main__":
    main()
