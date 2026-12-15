"""Generate detector-independent PLL samples with a binary64 scalar recurrence."""

import csv
import math
from pathlib import Path


def main():
    path = Path(__file__).resolve().parents[1] / 'tests/reference/pll_vectors.csv'
    with path.open('w', newline='') as stream:
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow(['error', 'angle_rad', 'frequency_hz'])
        integral = filtered = 0.0
        angle = 0.3
        alpha = -math.expm1(-math.tau * 20.0 * 0.001)
        for index in range(2048):
            error = math.sin(index * 0.031) * (0.2 if index < 1024 else 0.6)
            increment = 20.0 * 0.001 * error
            candidate = min(max(integral + increment, -math.tau * 10), math.tau * 20)
            control = 10.0 * error + candidate
            if not ((control > math.tau * 20 and candidate - integral > 0) or
                    (control < -math.tau * 10 and candidate - integral < 0)):
                integral = candidate
            control = min(max(10.0 * error + integral, -math.tau * 10), math.tau * 20)
            filtered += alpha * (control - filtered)
            frequency = min(max(50.0 + filtered / math.tau, 40.0), 70.0)
            angle = (angle + math.tau * frequency * 0.001) % math.tau
            writer.writerow([format(value, '.17g') for value in (error, angle, frequency)])


if __name__ == '__main__':
    main()
