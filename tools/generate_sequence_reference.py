"""Generate ideal two-sequence waveforms from independent rotating phasors."""

import csv
import math
from pathlib import Path


def main():
    path = Path(__file__).resolve().parents[1] / 'tests/reference/sequence_vectors.csv'
    with path.open('w', newline='') as stream:
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow(['alpha_d', 'alpha_q', 'beta_d', 'beta_q',
                         'positive_alpha', 'positive_beta', 'negative_alpha', 'negative_beta'])
        for positive, negative in [(1.0, 0.0), (0.0, 1.0), (1.0, 0.3), (0.1, 0.5), (0.0, 0.0)]:
            for index in range(128):
                phase = math.tau * index / 128
                pa, pb = positive * math.cos(phase), positive * math.sin(phase)
                na, nb = negative * math.cos(phase + 0.37), -negative * math.sin(phase + 0.37)
                # Lagging quadrature of cosine is sine; of sine is negative cosine.
                writer.writerow([format(value, '.17g') for value in
                                 (pa + na, pb - nb, pb + nb, -pa + na, pa, pb, na, nb)])


if __name__ == '__main__':
    main()
