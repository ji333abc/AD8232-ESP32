"""Capture AD8232 samples from UART or the Wi-Fi endpoint and save a plot and CSV."""

import argparse
import csv
import re
import struct
import sys
import time
from dataclasses import dataclass
from datetime import datetime
from math import isfinite, nan
from pathlib import Path
from urllib.request import urlopen


UART_BAUD = 115200
UART_SAMPLE_HZ = 360
UART_CODES_PER_MV = 16
WAVE_HEADER = struct.Struct('<IHBB')
MISSING_CODE = -2147483648


@dataclass(frozen=True)
class WaveFrame:
    sequence: int
    sample_hz: int
    codes_per_mv: float
    codes: tuple[int, ...]
    incremental: bool


def capture_uart(port_name, seconds):
    from serial import Serial

    target = max(1, round(seconds * UART_SAMPLE_HZ))
    samples = []
    with Serial(port_name, UART_BAUD, timeout=0.2) as port:
        deadline = time.monotonic() + seconds + 4
        pending = b''
        first_line = True
        while len(samples) < target and time.monotonic() < deadline:
            pending += port.read(min(max(port.in_waiting, 1), 4096))
            lines = pending.split(b'\n')
            pending = lines.pop()[-128:]
            for line in lines:
                if first_line:
                    first_line = False
                    continue
                line = line.strip()
                if re.fullmatch(rb'-?\d{1,5}', line):
                    code = int(line)
                    if -32768 <= code <= 32767:
                        samples.append(code)
                elif samples and line.startswith(b'# gap '):
                    match = re.fullmatch(rb'# gap prev=(\d{1,10}) next=(\d{1,10}) missing=(\d{1,10})', line)
                    if match:
                        previous, following, missing = map(int, match.groups())
                        # Accept sequence wrap, but ignore corrupt or inconsistent markers.
                        distance = (following - previous) & 0xffffffff
                        if max(following, previous) <= 0xffffffff and missing == distance - 1:
                            samples.extend([None] * min(missing, target - len(samples)))
                if len(samples) >= target:
                    break
    if not samples:
        raise ValueError(f'No ADC codes on {port_name}. Check H1 and use the UART-enabled firmware.')
    return samples[:target], UART_SAMPLE_HZ, UART_CODES_PER_MV


def read_wave(url):
    with urlopen(url, timeout=2) as response:
        payload = response.read(16385)
        codes_per_mv = float(response.headers.get('X-ECG-Codes-Per-mV', '8'))
        incremental = response.headers.get('X-ECG-Delta') == '1'
    if not WAVE_HEADER.size <= len(payload) <= 16384:
        raise ValueError('Invalid /wave frame size.')
    sequence, sample_hz, _, window_seconds = WAVE_HEADER.unpack_from(payload)
    body = payload[WAVE_HEADER.size:]
    if (not sample_hz or not window_seconds or not isfinite(codes_per_mv) or codes_per_mv <= 0
            or len(body) % 4 or len(body) // 4 > sample_hz * window_seconds):
        raise ValueError('Invalid /wave sample metadata.')
    codes = tuple(code for (code,) in struct.iter_unpack('<i', body))
    return WaveFrame(sequence, sample_hz, codes_per_mv, codes, incremental)


def capture_wifi(base_url, seconds):
    url = f'{base_url.rstrip("/")}/wave'
    initial = read_wave(url)
    sequence = initial.sequence
    target = max(1, round(seconds * initial.sample_hz))
    samples = []
    deadline = time.monotonic() + seconds + 6
    while len(samples) < target and time.monotonic() < deadline:
        time.sleep(0.15)
        frame = read_wave(f'{url}?after={sequence}')
        advanced = (frame.sequence - sequence) & 0xffffffff
        if advanced >= 0x80000000 or (frame.sample_hz, frame.codes_per_mv) != (initial.sample_hz, initial.codes_per_mv):
            raise ValueError('The device restarted or changed sample settings during capture.')
        if frame.incremental and len(frame.codes) != advanced:
            raise ValueError('Inconsistent /wave delta frame.')
        if not advanced:
            continue
        missing = min(max(0, advanced - len(frame.codes)), target - len(samples))
        samples.extend([None] * missing)
        new_codes = frame.codes[-advanced:][:target - len(samples)]
        samples.extend(None if code == MISSING_CODE else code for code in new_codes)
        sequence = frame.sequence
    if not any(code is not None for code in samples):
        raise ValueError('No usable ECG samples from /wave. Check the board for leads-off or ADC errors.')
    return samples, initial.sample_hz, initial.codes_per_mv


def save_capture(output, samples, sample_hz, codes_per_mv, source, plt):
    output.parent.mkdir(parents=True, exist_ok=True)
    seconds = [i / sample_hz for i in range(len(samples))]
    voltage_mv = [code / codes_per_mv if code is not None else nan for code in samples]

    csv_path = output.with_suffix('.csv')
    with csv_path.open('w', encoding='utf-8', newline='') as table:
        writer = csv.writer(table)
        writer.writerow(('time_s', 'adc_code', 'voltage_mv'))
        for t, code, mv in zip(seconds, samples, voltage_mv):
            writer.writerow((f'{t:.6f}', code, f'{mv:.6f}' if code is not None else ''))

    figure, axes = plt.subplots(2, 1, figsize=(12, 6.5), layout='constrained')
    detail_start = max(0, len(samples) - round(2.5 * sample_hz))
    figure.suptitle(f'AD8232 ECG | {source} | {sample_hz} samples/s')
    for axis, start, title in zip(axes, (0, detail_start), ('Full capture', 'Last 2.5 s')):
        axis.plot(seconds[start:], voltage_mv[start:], color='#126f82', linewidth=0.9)
        axis.axhline(0, color='#9e5353', linewidth=0.8, linestyle='--')
        axis.set(title=title, xlabel='Time (s)', ylabel='Voltage (mV)')
        axis.grid(alpha=0.26)
    figure.savefig(output, dpi=150)
    plt.close(figure)
    return csv_path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    transport = parser.add_mutually_exclusive_group(required=True)
    transport.add_argument('--port', metavar='COM4', help='UART at 115200 baud')
    transport.add_argument('--wifi', nargs='?', const='http://192.168.4.1', metavar='URL',
                           help='Read /wave from the ECG hotspot')
    parser.add_argument('--seconds', type=float, default=10, help='Capture duration (default: 10)')
    parser.add_argument('--output', type=Path, help='PNG path. The CSV uses the same stem.')
    args = parser.parse_args()
    if not isfinite(args.seconds) or args.seconds <= 0:
        parser.error('--seconds must be a positive number')

    try:
        import matplotlib

        matplotlib.use('Agg')
        from matplotlib import pyplot as plt
    except ImportError as error:
        parser.exit(1, f'Plotting setup failed in {sys.executable}: {error}\n'
                    'Run this script with a Python environment that has matplotlib installed.\n')

    output = args.output or (Path(__file__).resolve().parents[1] / 'captures' /
                             f'ecg_{datetime.now():%Y%m%d_%H%M%S_%f}.png')
    output = output.with_suffix('.png')
    try:
        if args.port:
            print(f'Capturing from {args.port} at {UART_BAUD} baud ...', flush=True)
            samples, rate, scale = capture_uart(args.port, args.seconds)
            source = f'UART {args.port} (nominal time)'
        else:
            print(f'Capturing from {args.wifi} ...', flush=True)
            samples, rate, scale = capture_wifi(args.wifi, args.seconds)
            source = 'Wi-Fi display waveform'
        csv_path = save_capture(output, samples, rate, scale, source, plt)
    except (ImportError, OSError, ValueError) as error:
        parser.exit(1, f'Capture failed: {error}\n')
    usable = sum(code is not None for code in samples)
    print(f'{usable}/{len(samples)} valid samples, {len(samples) / rate:.2f} s at {rate} samples/s')
    print(f'Plot: {output.resolve()}\nData: {csv_path.resolve()}')


if __name__ == '__main__':
    main()
