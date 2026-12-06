"""Deterministic offline NICAM modem regression. Run with make test-nicam."""
import os
import re
import shlex
import subprocess
import tempfile
from pathlib import Path

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
RATE = 1456000
FRAME = 728


def run(args, **kwargs):
    return subprocess.run(args, check=True, **kwargs)


def impair(iq, snr, hz, ppm, dropout):
    x = iq.astype(np.float64).reshape(-1, 2) - 127.5
    pos = np.arange(0, len(x) - 1, 1 + ppm * 1e-6)
    clock = np.arange(len(x))
    z = np.interp(pos, clock, x[:, 0]) + 1j * np.interp(pos, clock, x[:, 1])
    z *= np.exp(2j * np.pi * hz / RATE * np.arange(len(z)))
    sigma = np.sqrt(np.mean(abs(z) ** 2) / (2 * 10 ** (snr / 10)))
    rng = np.random.default_rng(728)
    if dropout:
        z[len(z) // 2:len(z) // 2 + RATE // 100] = 0
    z += sigma * (rng.normal(size=len(z)) + 1j * rng.normal(size=len(z)))
    pairs = np.column_stack((z.real, z.imag))
    return np.clip(np.rint(pairs + 127.5), 0, 255).astype('u1')


def expected_bits(rectangular):
    # Recover the transmitted dibits directly from the unshaped TX symbols.
    xy = rectangular.reshape(-1, 4, 2)[:, 0].astype(float) - 127.5
    quarter = np.rint(np.arctan2(xy[:, 1], xy[:, 0]) * 2 / np.pi).astype(int)
    step = np.diff(quarter, prepend=0) % 4
    return np.array([[0, 0], [1, 0], [1, 1], [0, 1]], dtype='u1')[step].ravel()


def check_bits(actual, expected, dropout):
    # Match each known frame locally. A slip changes the alignment for later frames.
    # Record unalignable frames separately from bit errors in aligned frames.
    actual = np.frombuffer(actual, dtype='u1')
    counts = []
    offset = 0
    for start in range(0, len(expected), FRAME):
        ref = expected[start:start + FRAME]
        offsets = [k for k in range(offset - 12, offset + 13, 2)
                   if 0 <= start + k <= len(actual) - FRAME]
        if not offsets:
            counts.append(None)
            continue
        errors, lag = min((np.count_nonzero(actual[start+k:start+k+FRAME] != ref), k)
                          for k in offsets)
        if errors < FRAME // 4:
            counts.append(errors)
            offset = lag
        else:
            counts.append(None)
    aligned = [n for n in counts if n is not None]
    assert aligned, 'no aligned reference frames'
    missing = len(counts) - len(aligned)
    wrong = sum(aligned)
    print('  aligned bits {}, wrong {}, unaligned frames {}, first perfect frame {}'.format(
        len(aligned) * FRAME, wrong, missing, counts.index(0)))
    if dropout:
        end = len(counts) // 2 + 10
        recovery = counts[end:].index(0)
        print('  first perfect frame after 10 ms dropout: +{} ms'.format(recovery))
        assert recovery < 10
    return wrong, missing


def test(directory):
    cc = shlex.split(os.environ.get('CC', 'cc'))
    for probe, libs in [('nicam_rrc', []), ('nicam_bits', [ROOT / 'src/metadata/uecp.c', ROOT / 'src/metadata/uecp_udp.c'])]:
        run(cc + ['-O3', '-std=c11', ROOT / 'tests' / (probe + '.c'), '-o',
                  directory / probe] + libs + ['-lm'])
    run([directory / 'nicam_rrc'])
    n = np.arange(32000)
    pcm = np.column_stack((9000 * np.sin(n * 0.13), 11000 * np.cos(n * 0.17)))
    pcm.astype('<i2').tofile(directory / 'stereo.pcm')
    tx = [ROOT / 'nicam-pluto-tx', '--source', 'pcm', '--pcm-in', directory / 'stereo.pcm',
          '--seconds', '1']
    for name, options in [('shaped', []), ('rect', ['--no-pulse-shape'])]:
        run(tx + options + ['--iq-out', directory / name])
    reference = expected_bits(np.fromfile(directory / 'rect', dtype='u1'))
    # EN 300 163 §§4.1.3 and 4.2.1–3. Test the actual transmitted dibits
    # against the prescribed FAW and scrambled stereo header across 16 frames.
    frames = reference.reshape(-1, FRAME)
    pn = np.array(list(map(int, '00000111101111100010')))
    assert np.all(frames[:, :8] == [0, 1, 0, 0, 1, 1, 1, 0])
    header = frames[:, 8:24] ^ pn[:16]
    assert np.array_equal(header[:, 0], np.arange(len(frames)) % 16 < 8)
    assert not np.any(header[:, 1:])  # stereo, C4=0, unused AD bits
    clean = np.fromfile(directory / 'shaped', dtype='u1')
    for name, args in [('clean', None), ('offset/clock', (16, 3000, 30, False)),
                       ('weak', (8, -3000, -30, False)), ('dropout', (16, 3000, 30, True))]:
        print(name)
        iq = clean if args is None else impair(clean, *args)
        data = iq.tobytes()
        def decode(exe, chunk, extra=()):
            return run([exe, '--adaptive-fixed', '--chunk-bytes', str(chunk), *extra],
                       input=data, capture_output=True)
        decisions = decode(directory / 'nicam_bits', 32768).stdout
        assert decisions == decode(directory / 'nicam_bits', 4099).stdout
        wrong, missing = check_bits(decisions, reference, name == 'dropout')
        pcm = decode(ROOT / 'nicam-rx', 32768, ['--verbose'])
        frames, bad, concealed = map(int, re.search(rb'adaptive_decoded_frames=(\d+) adaptive_bad_frames=(\d+) concealed_frames=(\d+)',
                                        pcm.stderr).groups())
        print('  RX frames {}, bad {}, concealed {}, output PCM frames {}'.format(
            frames, bad, concealed, len(pcm.stdout) // 128))
        if name in ('clean', 'offset/clock'):
            assert wrong == 0 and missing <= 2 and frames >= 998 and bad <= 1
            assert pcm.stdout == decode(ROOT / 'nicam-rx', 8191).stdout
        elif name == 'dropout':
            assert missing <= 15 and wrong <= 200 and concealed > 0
            assert 998 <= len(pcm.stdout) // 128 <= 1000
        else:
            assert missing <= 15 and wrong <= 200 and frames >= 980

    # s16 input at twice the demodulator rate also crosses odd block boundaries.
    signed = (clean.astype(np.int16) * 128 - 16320).reshape(-1, 2)
    doubled = np.repeat(signed, 2, axis=0).astype('<i2').tobytes()
    params = [ROOT / 'nicam-rx', '--adaptive-fixed', '--iq-format', 's16',
              '--input-sample-rate', str(2 * RATE), '--frontend-lowpass-hz', '360000']
    pcm = run(params, input=doubled, capture_output=True).stdout
    assert len(pcm) >= 998 * 128
    assert pcm == run(params + ['--chunk-bytes', '8197'], input=doubled, capture_output=True).stdout


if __name__ == '__main__':
    with tempfile.TemporaryDirectory() as temp:
        test(Path(temp))
