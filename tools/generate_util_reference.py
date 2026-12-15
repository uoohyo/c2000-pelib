"""Generate exact affine-map and code-quantization vectors using Python integers."""

import csv
from fractions import Fraction
from pathlib import Path
import random


def main():
    root = Path(__file__).resolve().parents[1] / 'tests/reference'
    random_source = random.Random(20261215)
    with (root / 'util_mapping_vectors.csv').open('w', newline='') as stream:
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow(['kind', 'input', 'input_start', 'input_end',
                         'output_start', 'output_end', 'status', 'expected'])
        for kind, lower, upper in [(0, -(1 << 31), (1 << 31) - 1), (1, 0, (1 << 32) - 1)]:
            for index in range(256):
                values = [random_source.randint(lower, upper) for _ in range(5)]
                sample, start, end, output_start, output_end = values
                if index % 16 == 0:
                    start, end = lower, upper
                    sample = upper - 1
                    output_start, output_end = lower, upper
                if index % 16 == 1:
                    start, end = 0, 1
                result = int(Fraction(output_start * (end - start) +
                                      (sample - start) * (output_end - output_start), end - start))
                accepted = lower <= result <= upper
                writer.writerow([kind, sample, start, end, output_start, output_end,
                                 0 if accepted else 2, result if accepted else 99])
    with (root / 'util_quantization_vectors.csv').open('w', newline='') as stream:
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow(['input', 'min', 'max', 'max_code', 'expected'])
        for index in range(256):
            start = random_source.getrandbits(64)
            end = random_source.getrandbits(64)
            start, end = min(start, end), max(start, end)
            if index % 8 == 0:
                start, end = 0, (1 << 64) - 1
            sample = random_source.randint(start, end) if index % 2 else random_source.getrandbits(64)
            scale = [0, 1, 4095, 65535, (1 << 32) - 1, random_source.getrandbits(32)][index % 6]
            result = (min(max(sample, start), end) - start) * scale // (end - start)
            writer.writerow([sample, start, end, scale, result])


if __name__ == '__main__':
    main()
