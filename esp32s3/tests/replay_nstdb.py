"""Replay local MIT-BIH NSTDB 118e12 and 119e12 records through the host C pipeline."""

import argparse
import ctypes
from pathlib import Path

import numpy as np


def channels(record):
    # These two 360 Hz records use WFDB 212 (two signed 12-bit samples per triple).
    header = record.with_suffix('.hea').read_text().splitlines()
    if header[0].split()[1:] != ['2', '360', '650000'] or any(
            row.split()[1] != '212' for row in header[1:3]):
        raise ValueError(f'Unexpected NSTDB format in {record}')
    packed = np.fromfile(record.with_suffix('.dat'), np.uint8).reshape(650000, 3).astype(np.int32)
    lo, shared, hi = packed.T
    for row, values in zip(header[1:3], (lo + ((shared & 15) << 8), hi + ((shared >> 4) << 8))):
        values[values >= 2048] -= 4096
        fields = row.split()
        if values[0] != int(fields[5]) or (int(values.sum()) - int(fields[6])) % 65536:
            raise ValueError(f'Incorrect data or checksum for {record}')
        # Fixed bench gain, identical for both channels and both firmware versions.
        yield fields[-1], (values * 16).astype(np.int16)


def annotations(record):
    # MIT annotations in these records include non-beat notes and rhythm changes.
    words = np.fromfile(record.with_suffix('.atr'), '<u2')
    index = sample = 0
    while index < len(words):
        word = int(words[index])
        index += 1
        if not word:
            return
        kind, delta = divmod(word, 1024)
        if kind == 59:  # SKIP
            sample += (int(words[index]) << 16) + int(words[index + 1])
            index += 2
        elif kind == 63:  # AUX (padded to an even number of bytes)
            index += (delta + 1) // 2
        elif kind < 59:
            sample += delta
            if kind in (1, 3, 5, 8):  # N, R, V, A in these two records
                yield sample
    raise ValueError(f'Incomplete annotations for {record}')


def score(reference, detected):
    # Greedy one-to-one matching within 100 ms, excluding startup and the final partial beat.
    reference = [p for p in reference if 3600 <= p < 649800]
    detected = [int(p) for p in detected if 3600 <= p < 649800]
    hits = index = 0
    for peak in reference:
        while index < len(detected) and detected[index] < peak - 36:
            index += 1
        if index < len(detected) and detected[index] <= peak + 36:
            index += 1
            hits += 1
    return hits, len(detected) - hits, len(reference) - hits


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('library', type=Path)
    parser.add_argument('records', type=Path)
    args = parser.parse_args()
    replay = ctypes.CDLL(str(args.library.resolve())).replay_peaks
    replay.argtypes = [np.ctypeslib.ndpointer(np.int16, 1, flags='C_CONTIGUOUS'), ctypes.c_uint,
                       np.ctypeslib.ndpointer(np.uint32, 1, flags='C_CONTIGUOUS')]
    replay.restype = ctypes.c_uint
    print('record lead TP FP FN')
    for name in ('118e12', '119e12'):
        record = args.records / name
        reference = list(annotations(record))
        for lead, raw in channels(record):
            positions = np.empty(len(raw), dtype=np.uint32)
            count = replay(raw, len(raw), positions)
            print(name, lead, *score(reference, positions[:count]))


if __name__ == '__main__':
    main()
