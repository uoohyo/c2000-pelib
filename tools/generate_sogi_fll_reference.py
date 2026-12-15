"""Generate binary64 FLL references without calling production code.

Input/output histories define the retuning convention. The fixed-frequency
SOGI reference independently uses trapezoidal state-space integration.
"""
import csv
import math
from pathlib import Path

from generate_filter_reference import f32


def responses(inputs, initial=50.0):
    dt, gain = f32(0.0001), f32(math.sqrt(2.0))
    omega, frequency = 2 * math.pi * initial, initial
    u1 = u2 = d1 = d2 = q1 = q2 = 0.0
    for value in inputs:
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
        yield value, direct, quadrature, frequency, int(enabled)
        u2, u1, d2, d1, q2, q1 = u1, value, d1, direct, q1, quadrature


def transient_inputs():
    phase = 0.0
    for index in range(12000):
        phase += 2 * math.pi * (55 if 2000 <= index < 6000 else 50) * f32(0.0001)
        value = f32(math.sin(phase + (0.7 if index >= 8000 else 0.0)))
        if 6000 <= index < 8000:
            value = 0.0
        if index >= 10000:
            value = f32(value + 0.1 * math.sin(3 * phase) + 0.05)
        yield value


def tracking_inputs(initial, amplitude):
    phase = 0.0
    for index in range(90000):
        target = initial + (5 if 30000 <= index < 60000 else 0)
        phase += 2 * math.pi * target * f32(0.0001)
        yield f32(f32(amplitude) * f32(math.sin(phase)))


def tracking_rows():
    for amplitude in (0.1, 0.5, 1.0):
        for initial in (50.0, 60.0):
            samples = iter(responses(tracking_inputs(initial, amplitude), initial))
            for segment in range(3):
                target = initial + (5 if segment == 1 else 0)
                last_outside, low, high = -1, math.inf, -math.inf
                for index in range(30000):
                    frequency = next(samples)[3]
                    if abs(frequency - target) > 0.1:
                        last_outside = index
                    if index >= 29000:
                        low, high = min(low, frequency), max(high, frequency)
                yield initial, amplitude, target, frequency, high - low, (last_outside + 1) * f32(0.0001)


def write_csv(name, header, rows):
    path = Path(__file__).resolve().parents[1] / 'tests/reference' / name
    with path.open('w', newline='') as stream:
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow(header)
        for row in rows:
            writer.writerow([format(value, '.17g') for value in row])


def main():
    write_csv('sogi_fll_vectors.csv',
              ['input_pu', 'in_phase', 'quadrature', 'frequency_hz', 'adaptation'],
              responses(transient_inputs()))
    write_csv('sogi_fll_tracking.csv',
              ['initial_hz', 'amplitude_pu', 'target_hz', 'final_hz', 'ripple_hz', 'settle_s'],
              tracking_rows())


if __name__ == '__main__':
    main()
