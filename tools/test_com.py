import serial
import sys

port = sys.argv[1] if len(sys.argv) > 1 else "COM6"
try:
    ser = serial.Serial(port, 115200, timeout=2)
    print(f"{port} opened OK, reading 5 lines...")
    for i in range(5):
        line = ser.readline()
        if line:
            print(line.decode("utf-8", errors="replace").rstrip())
        else:
            print(f"(timeout {i+1})")
    ser.close()
    print("Done")
except Exception as e:
    print(f"ERROR: {e}")
