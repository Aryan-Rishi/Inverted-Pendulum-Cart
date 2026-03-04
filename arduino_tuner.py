import argparse
import serial
import time

def send_serial_command(port, baudrate, cmd):
    try:
        with serial.Serial(port, baudrate, timeout=1) as ser:
            time.sleep(1.5) # Allow ESP32 a moment to initialize connection
            msg = cmd + '\n'
            ser.write(msg.encode())
            print(f"Sent to {port}: {cmd}")
            time.sleep(0.1)
            while ser.in_waiting:
                print(f"Response: {ser.readline().decode('utf-8').strip()}")
    except Exception as e:
        print(f"Serial Error: {e}\nEnsure PySerial is installed: pip install pyserial")

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Tune ESP32 Pendulum Controller over Serial USB")
    parser.add_argument("--port", type=str, required=True, help="USB Serial Port (e.g. COM3 or /dev/ttyUSB0)")
    parser.add_argument("--baud", type=int, default=115200, help="Baudrate (default: 115200)")
    parser.add_argument("--k", type=str, help="LQR K Matrix values space separated (e.g. '10.5 2.1 -5.0 0.1 0 0')")
    parser.add_argument("--target", type=float, help="Set target position (m)")
    parser.add_argument("--mission", type=str, choices=["A", "B", "C"], help="Run Mission A, B, or C directly")
    parser.add_argument("--tune", type=str, choices=["on", "off"], help="Toggle tuning mode (Disables motors during K transmission)")
    
    args = parser.parse_args()
    
    if args.tune:
        cmd = f"TUNE {args.tune.upper()}"
        send_serial_command(args.port, args.baud, cmd)
        
    if args.mission:
        print(f"Executing Mission {args.mission}...")
        cmd = f"MISSION {args.mission}"
        send_serial_command(args.port, args.baud, cmd)
        
    elif args.k:
        values = args.k.split()
        if len(values) not in [6, 12]:
            print("Warning: Expected 6 or 12 values for K matrix (1 or 2 motors, 6 states).")
        cmd = f"K {args.k}"
        send_serial_command(args.port, args.baud, cmd)
        
    if args.target is not None:
        cmd = f"TARGET {args.target}"
        send_serial_command(args.port, args.baud, cmd)
        
    print("Done.")
