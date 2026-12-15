import argparse
import time

import serial

ap = argparse.ArgumentParser()
ap.add_argument('port')
ap.add_argument('--send', action='append', default=[], help='一次性发送，可重复')
ap.add_argument('--stream', default='', help='持续发送（覆盖 --hz）')
ap.add_argument('--hz', type=float, default=20.0)
ap.add_argument('--seconds', type=float, default=3.0)
ap.add_argument('--baud', type=int, default=921600)
args = ap.parse_args()

ser = serial.Serial(args.port, args.baud, timeout=0.05)
time.sleep(2.5)
ser.reset_input_buffer()
print('CONNECTED', args.port, args.baud)

t0 = time.time()
last_stream = 0.0
for cmd in args.send:
    ser.write((cmd + '\n').encode())
    print('>>', cmd)

while time.time() - t0 < args.seconds:
    chunk = ser.read(4096)
    if chunk:
        for line in chunk.decode('utf-8', 'replace').replace('\r', '').split('\n'):
            line = line.strip()
            if line and line.isprintable():
                print('%6.2fs  %s' % (time.time() - t0, line))
    if args.stream and time.time() - last_stream >= 1.0 / args.hz:
        ser.write((args.stream + '\n').encode())
        last_stream = time.time()

ser.close()
print('DONE')
