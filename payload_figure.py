"""Plot every second of the retained 100 g source course from all 1 ms ticks."""
import gzip
from hashlib import sha256
import json
from pathlib import Path
import tarfile

import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parent
DATA = ROOT / 'verification/payload-cold'
WIRE = np.dtype([('tick', '<u4'), ('compute_ns', '<u8'), ('state', '<f8', (18,))])


def main():
    protocol = json.loads((DATA / 'protocol.json').read_bytes())
    grades = json.loads((DATA / 'recordings/independent-source-300s.json').read_bytes())['controllers']
    target = np.array(protocol['target_m'])
    labels = [('stationary-entry', 'Approach and hold', '#087466'),
              ('released-ss-epi', 'Released SS-Epi', '#ac5434')]
    fig, axes = plt.subplots(1, 2, figsize=(9.2, 2.95), layout='constrained')
    with tarfile.open(DATA / 'recordings/source-paired-300s.tar.gz', 'r:gz') as archive:
        for policy, label, color in labels:
            with archive.extractfile('result/' + policy + '.bin.gz') as member:
                raw = gzip.decompress(member.read())
            grade = grades[policy]
            if sha256(raw).hexdigest() != grade['physics_prefix_sha256']:
                raise ValueError('The physical trace differs from the independently graded course')
            rows = np.frombuffer(raw, dtype=WIRE)
            if not np.array_equal(rows['tick'], np.arange(1, 300001)):
                raise ValueError('Expected 300,000 consecutive signed ticks')
            state = rows['state']
            sq_mm = np.sum((1000 * (state[:, 15:18] - target))**2, axis=1)
            if abs(np.sqrt(sq_mm.mean()) - grade['whole_rmse_mm']) > 1e-8:
                raise ValueError('Whole-course score differs from published grade')
            speed = np.abs(state[:, 3:6]).max(axis=1)
            times = np.arange(1, 301) - .5
            axes[0].plot(times, np.sqrt(sq_mm.reshape(300, 1000).mean(axis=1)), label=label, color=color, lw=1.4)
            axes[1].plot(times, speed.reshape(300, 1000).max(axis=1), label=label, color=color, lw=1.4)
    axes[0].set_ylabel('Tool RMS error (mm)')
    axes[1].set_ylabel('Peak joint speed (rad/s)')
    axes[1].axhline(protocol['peak_speed_rad_s'], color='#333e46', ls='--', lw=.9)
    axes[1].text(297, 2.08, '2 rad/s limit', ha='right', va='bottom', fontsize=8)
    for ax in axes:
        ax.set_xlim(0, 300)
        ax.set_xlabel('Time from cold start (s)')
        ax.grid(axis='y', color='#d5dede', lw=.6)
        ax.spines[['top','right']].set_visible(False)
    axes[0].legend(loc='upper left', fontsize=8, frameon=False)
    fig.savefig(ROOT / 'figures/known-load-300s.png', dpi=155)


if __name__ == '__main__':
    main()
