if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Tune ESP32 Pendulum Controller over UDP")
    parser.add_argument("--ip", type=str, required=True, help="IP Address of ESP32")
    parser.add_argument("--port", type=int, default=8888, help="UDP Port")
    parser.add_argument("--k", type=str, help="LQR K Matrix values space separated (e.g. '10.5 2.1 -5.0 0.1 0 0')")
    parser.add_argument("--target", type=float, help="Set target position (m)")
    parser.add_argument("--mission", type=str, choices=["A", "B", "C"], help="Run Mission A, B, or C directly")
    
    args = parser.parse_args()
    
    if args.mission:
        print(f"Executing Mission {args.mission}...")
        cmd = f"MISSION {args.mission}"
        send_udp_command(args.ip, args.port, cmd)
        
    elif args.k:
        # Validate roughly
        values = args.k.split()
        if len(values) not in [6, 12]:
            print("Warning: Expected 6 or 12 values for K matrix (1 or 2 motors, 6 states).")
        
        cmd = f"K {args.k}"
        send_udp_command(args.ip, args.port, cmd)
        
    if args.target is not None:
        cmd = f"TARGET {args.target}"
        send_udp_command(args.ip, args.port, cmd)
        
    print("Done.")
