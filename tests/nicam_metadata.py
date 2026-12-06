"""Loop UECP through direct NICAM IQ, using a UDP recorder as the RDS encoder."""
import binascii
import json
from pathlib import Path
import socket
import subprocess
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]


def packet(elements):
    body = bytes([0, 0, 0, len(elements)]) + elements
    crc = binascii.crc_hqx(body, 65535) ^ 65535
    escaped = bytearray([254])
    for byte in body + crc.to_bytes(2, 'big'):
        escaped.extend([253, byte - 253] if byte >= 253 else [byte])
    return bytes(escaped) + b'\xff'


def rt(text):
    return bytes([10, 0, 0, len(text)+1, 1]) + text


def run_test(directory):
    iq = directory / 'capture.iq'
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
        sender.bind(('127.0.0.1', 0))
        port = sender.getsockname()[1]
    args = [ROOT / 'nicam-pluto-tx', '--uecp-in', '127.0.0.1:' + str(port),
            '--pcm-in', '-', '--source', 'pcm', '--pcm-timeout-ms', '5000',
            '--seconds', '3', '--iq-out', iq]
    initial = b'First artist - First title'
    final = b'Second artist - ' + b'x' * 48
    with subprocess.Popen(args, stdin=subprocess.PIPE) as tx:
        # The file opens after the UDP bind. PCM input gates the frame clock.
        for _ in range(500):
            if iq.exists():
                break
            assert tx.poll() is None
            time.sleep(.01)
        assert iq.exists()
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
            address = ('127.0.0.1', port)
            udp.sendto(packet(b'\x02\0\0STUDIO A' + rt(initial)), address)
            tx.stdin.write(bytes(128 * 1200))
            tx.stdin.flush()
            udp.sendto(packet(rt(final)), address)
            broken = bytearray(packet(rt(b'Bad')))
            broken[9] ^= 1
            udp.sendto(broken, address)
        tx.communicate(timeout=10)
        assert tx.returncode == 0

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as recorder, iq.open('rb') as source:
        recorder.bind(('127.0.0.1', 0))
        status = directory / 'status.json'
        rx = subprocess.run([ROOT / 'nicam-rx', '--adaptive-fixed', '--stats-json', status,
                             '--stats-json-every', '250', '--uecp-out',
                             '127.0.0.1:' + str(recorder.getsockname()[1])],
                            stdin=source, capture_output=True, check=True, timeout=30)
        assert len(rx.stdout) >= 2998 * 128
        stats = json.loads(status.read_text())
        assert stats['radiotext'] == final.decode() and stats['station_id'] == 'STUDIO A', stats
        recorder.setblocking(False)
        received = []
        try:
            while True:
                received.append(recorder.recv(1024))
        except BlockingIOError:
            pass
        assert received == [packet(rt(initial)), packet(rt(final))], received


if __name__ == '__main__':
    with tempfile.TemporaryDirectory() as tmp:
        run_test(Path(tmp))
    print('NICAM PS and RadioText UDP loop passed')
