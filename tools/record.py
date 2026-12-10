#!/usr/bin/env python3
"""Record raw IMU data from the SynapSense board into a labelled CSV file.

    ~/.platformio/penv/bin/python tools/record.py LABEL [SECONDS]

Example:  tools/record.py walking 120
The file goes to data/LABEL_<date>_<time>.csv and can be replayed through the
detector on the PC with tools/analyze.py.

Needs pyserial, which PlatformIO's own Python already has.
"""
import argparse
import datetime
import glob
import pathlib
import sys
import time

import serial

SAMPLE_RATE_HZ = 53.9  # measured rate of our board's sensor (52 Hz nominal); only for the printed duration
BAUD = 115200


def find_port():
    ports = glob.glob('/dev/cu.usbmodem*') + glob.glob('/dev/ttyACM*')
    if not ports:
        sys.exit('No board found. Plug the XIAO in with a data-capable USB cable.')
    return ports[0]


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('label', help='what is being recorded, e.g. walking, brushing, shake')
    parser.add_argument('seconds', nargs='?', type=float, default=60.0)
    parser.add_argument('--port', default=None, help='serial port (default: auto-detect)')
    parser.add_argument('--countdown', type=int, default=3, help='seconds to get ready')
    args = parser.parse_args()

    out_dir = pathlib.Path(__file__).resolve().parent.parent / 'data'
    out_dir.mkdir(exist_ok=True)
    stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    csv_path = out_dir / f'{args.label}_{stamp}.csv'
    log_path = csv_path.with_suffix('.log')

    for remaining in range(args.countdown, 0, -1):
        print(f'starting in {remaining}...', flush=True)
        time.sleep(1)

    samples = []
    events = []
    with serial.Serial(args.port or find_port(), BAUD, timeout=0.5) as port:
        port.reset_input_buffer()
        port.write(b'R')  # raw stream on
        print(f'RECORDING "{args.label}" for {args.seconds:.0f} s', flush=True)
        start = time.time()
        next_report = 10
        try:
            while time.time() - start < args.seconds:
                line = port.readline().decode('ascii', 'replace').strip()
                if line.startswith('R,'):
                    fields = line.split(',')
                    if len(fields) == 8:
                        samples.append(fields[1:])
                elif line.startswith(('STATE,', 'BLE,')):
                    events.append(f'{time.time() - start:7.1f}s  {line}')
                    print('   board:', line, flush=True)
                elapsed = time.time() - start
                if elapsed >= next_report:
                    print(f'   {elapsed:.0f} s', flush=True)
                    next_report += 10
        finally:
            port.write(b'r')  # raw stream off
            port.flush()
            time.sleep(0.7)  # the board polls its console twice a second

    if not samples:
        sys.exit('No samples received. Is the SynapSense firmware running on the board?')

    with open(csv_path, 'w') as f:
        f.write('seq,ax,ay,az,gx,gy,gz\n')
        for fields in samples:
            f.write(','.join(fields) + '\n')
    log_path.write_text('\n'.join(events) + ('\n' if events else ''))

    first, last = int(samples[0][0]), int(samples[-1][0])
    lost = (last - first + 1) - len(samples)
    print(f'saved {len(samples)} samples ({len(samples) / SAMPLE_RATE_HZ:.1f} s) to {csv_path}')
    if lost:
        print(f'WARNING: {lost} samples missing from the stream')


if __name__ == '__main__':
    main()
