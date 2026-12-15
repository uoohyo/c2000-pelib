"""Generate binary64 W3C biquad reference vectors without calling the C library."""

import csv
import math
from pathlib import Path
import struct


def f32(value):
    return struct.unpack('f', struct.pack('f', value))[0]


def coefficients(kind, frequency, quality, sample_time):
    angle = math.tau * frequency * sample_time
    cosine = math.cos(angle)
    alpha = math.sin(angle) / (2.0 * quality)
    denominator = 1.0 + alpha
    numerators = [(1.0 - cosine) / 2.0, 1.0 - cosine, (1.0 - cosine) / 2.0]
    if kind == 1:
        numerators = [(1.0 + cosine) / 2.0, -(1.0 + cosine), (1.0 + cosine) / 2.0]
    elif kind == 2:
        numerators = [alpha, 0.0, -alpha]
    elif kind == 3:
        numerators = [1.0, -2.0 * cosine, 1.0]
    return [value / denominator for value in numerators] + [-2.0 * cosine / denominator,
                                                           (1.0 - alpha) / denominator]


def main():
    path = Path(__file__).resolve().parents[1] / 'tests/reference/filter_vectors.csv'
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('w', newline='') as stream:
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow(['kind', 'input', 'output'])
        for kind in range(4):
            b0, b1, b2, a1, a2 = coefficients(kind, f32(100.25), f32(0.707), f32(0.0001))
            # Transposed direct form II is independent of the production history layout.
            delay1 = delay2 = 0.0
            for index in range(512):
                value = f32(1.0 if index < 128 else
                            math.sin(math.tau * 73.0 * index * f32(0.0001)) +
                            0.2 * math.sin(math.tau * 1100.0 * index * f32(0.0001)))
                output = b0 * value + delay1
                delay1, delay2 = b1 * value - a1 * output + delay2, b2 * value - a2 * output
                writer.writerow([kind, format(value, '.17g'), format(output, '.17g')])
    print(path)


if __name__ == '__main__':
    main()
