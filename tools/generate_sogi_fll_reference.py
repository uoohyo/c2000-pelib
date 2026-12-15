"""Generate binary64 FLL reference with frequency-dependent transfer coefficients.

Input/output histories define the retuning convention. The fixed-frequency
SOGI reference independently uses trapezoidal state-space integration.
"""
import csv
import math
from pathlib import Path

from generate_filter_reference import f32


def main():
    dt, gain = f32(0.0001), f32(math.sqrt(2.0))
    omega, frequency, phase = 2 * math.pi * 50, 50.0, 0.0
    u1 = u2 = d1 = d2 = q1 = q2 = 0.0
    rows = []
    for index in range(12000):
        phase += 2 * math.pi * (55 if 2000 <= index < 6000 else 50) * dt
        value = f32(math.sin(phase + (0.7 if index >= 8000 else 0.0)))
        if 6000 <= index < 8000:
            value = 0.0
        if index >= 10000:
            value = f32(value + 0.1 * math.sin(3 * phase) + 0.05)
        tangent = math.tan(math.pi * frequency * dt)
        denominator = 1 + gain * tangent + tangent * tangent
        b0 = gain * tangent / denominator
        q0 = gain * tangent * tangent / denominator
        a1 = 2 * (tangent * tangent - 1) / denominator
        a2 = (1 - gain * tangent + tangent * tangent) / denominator
        direct = b0 * (value - u2) - a1 * d1 - a2 * d2
        quadrature = q0 * (value + 2 * u1 + u2) - a1 * q1 - a2 * q2
        enabled = direct * direct + quadrature * quadrature >= f32(0.05) ** 2
        if enabled:
            omega -= 10000 * (value - direct) * quadrature * dt
            omega = min(2 * math.pi * 70, max(2 * math.pi * 40, omega))
            frequency = omega / (2 * math.pi)
        rows.append([format(v, '.17g') for v in (value, direct, quadrature, frequency)] + [int(enabled)])
        u2, u1, d2, d1, q2, q1 = u1, value, d1, direct, q1, quadrature
    path = Path(__file__).resolve().parents[1] / 'tests/reference/sogi_fll_vectors.csv'
    with path.open('w', newline='') as stream:
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow(['input_pu', 'in_phase', 'quadrature', 'frequency_hz', 'adaptation'])
        writer.writerows(rows)


if __name__ == '__main__':
    main()
