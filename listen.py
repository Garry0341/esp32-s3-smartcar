#!/usr/bin/env python3
"""SmartCarcode serial log monitor + auto-save to file.
Usage: python listen.py [COMx]
Saves log to D:\\SmartCarcode\\logs\\log_<timestamp>.txt
Press Ctrl+C to stop.
"""
import sys
import os
import time
import serial

port = sys.argv[1] if len(sys.argv) > 1 else 'COM12'
log_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'logs')
os.makedirs(log_dir, exist_ok=True)
ts = time.strftime('%Y%m%d_%H%M%S')
log_path = os.path.join(log_dir, 'log_%s.txt' % ts)

ser = serial.Serial(port, 115200, timeout=1)
print('Listening on', port)
print('Log file:', log_path)
print('Press Ctrl+C to stop and save')

with open(log_path, 'w', encoding='utf-8') as f:
    try:
        while True:
            line = ser.readline()
            if line:
                text = line.decode('utf-8', 'ignore').rstrip()
                print(text)
                f.write(text + '\n')
                f.flush()
    except KeyboardInterrupt:
        print('\nstopped. Log saved to:')
        print(log_path)
        ser.close()
