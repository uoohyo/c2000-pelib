"""Independent sector-dwell SVPWM and trigonometric third-harmonic references."""

import csv
import math
from pathlib import Path


def main():
    path = Path(__file__).resolve().parents[1] / 'tests/reference/svpwm_vectors.csv'
    with path.open('w', newline='') as stream:
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow(['kind', 'alpha', 'beta', 'dc_link', 'duty_a', 'duty_b', 'duty_c', 'saturated'])
        dc_link = 400.0
        for fraction in (0.0, 0.1, 0.5, 0.9, 2.0):
            for degrees in range(0, 360, 5):
                angle = math.radians(degrees)
                alpha = dc_link * fraction * math.cos(angle)
                beta = dc_link * fraction * math.sin(angle)
                sector = min(degrees // 60, 5)
                relative = angle - sector * math.pi / 3
                first = math.sqrt(3) * fraction * math.sin(math.pi / 3 - relative)
                second = math.sqrt(3) * fraction * math.sin(relative)
                total = first + second
                saturated = total > 1
                if saturated:
                    first, second = first / total, second / total
                zero = (1 - first - second) / 2
                patterns = [(zero + first + second, zero + second, zero),
                            (zero + first, zero + first + second, zero),
                            (zero, zero + first + second, zero + second),
                            (zero, zero + first, zero + first + second),
                            (zero + second, zero, zero + first + second),
                            (zero + first + second, zero, zero + first)]
                writer.writerow([0] + [format(x, '.17g') for x in
                                      (alpha, beta, dc_link, *patterns[sector])] + [int(saturated)])
                phases = [fraction * (math.cos(angle - k * math.tau / 3) - math.cos(3 * angle) / 6)
                          for k in range(3)]
                peak = max(abs(x) for x in phases)
                saturated = peak > 0.5
                if saturated:
                    phases = [x * (0.5 / peak) for x in phases]
                writer.writerow([1] + [format(x, '.17g') for x in
                                      (alpha, beta, dc_link, *(0.5 + x for x in phases))] + [int(saturated)])


if __name__ == '__main__':
    main()
