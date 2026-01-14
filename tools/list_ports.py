#!/usr/bin/env python3
"""List available serial ports."""

import serial.tools.list_ports

def main():
    ports = serial.tools.list_ports.comports()
    if not ports:
        print("No serial ports found.")
        return
    
    print("Available serial ports:")
    for port in ports:
        print(f"  {port.device} - {port.description}")

if __name__ == "__main__":
    main()
