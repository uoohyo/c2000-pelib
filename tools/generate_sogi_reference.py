"""Generate SOGI vectors using a binary64 trapezoidal state-space model."""

import csv
import math
from pathlib import Path
from generate_filter_reference import f32


def main():
    path = Path(__file__).resolve().parents[1] / 'tests/reference/sogi_vectors.csv'
    sample_time = f32(0.0001)
    gain = f32(math.sqrt(2.0))
    tangent = math.tan(math.pi * 50.0 * sample_time)
    denominator = 1.0 + gain * tangent + tangent * tangent
    phase = 0.0
    in_phase = quadrature = previous_input = 0.0
    with path.open('w', newline='') as stream:
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow(['input', 'in_phase', 'quadrature'])
        for index in range(2048):
            frequency = 50.0 if index < 1024 else 55.0
            phase += math.tau * frequency * sample_time
            if index == 512:
                phase += 0.7
            amplitude = 1.0 if index < 1536 else 0.5
            value = f32(amplitude * math.sin(phase) +
                        0.1 * math.sin(3.0 * phase) + 0.05 * math.sin(5.0 * phase) +
                        0.02 * math.sin(7.0 * phase))
            rhs1 = ((1.0 - gain * tangent) * in_phase - tangent * quadrature +
                    gain * tangent * (value + previous_input))
            rhs2 = tangent * in_phase + quadrature
            in_phase = (rhs1 - tangent * rhs2) / denominator
            quadrature = rhs2 + tangent * in_phase
            previous_input = value
            writer.writerow([format(item, '.17g') for item in (value, in_phase, quadrature)])
    print(path)


if __name__ == '__main__':
    main()
