"""Follow one Openhouse motion capture or replay it with a saved Quest trace."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import time

from position_compare import Comparison, Sample, np, norm, Alignment
from body_prediction import Heading, HeadMount


def lines(stream):
    while True:
        pos = stream.tell()
        line = stream.readline()
        if not line.endswith('\n'):
            stream.seek(pos)
            break
        yield line


class Head:
    def __init__(self, path):
        self.stream = path.open()
        self.pending = None
        self.last = None
        self.epoch = None
        self.first = None
        self.count = 0
        self.moving = False

    def read(self, t, comparison):
        while True:
            if self.pending is None:
                line = next(lines(self.stream), None)
                if not line:
                    break
                self.pending = np.fromstring(line, sep=',')
            if self.pending[0] > t:
                break
            stamp, epoch, x, y, z, tracked = self.pending
            self.pending = None
            point = np.array([x,y,z])
            if not tracked or not np.isfinite(point).all():
                self.last = None
                continue
            if (epoch != self.epoch or self.last is None or stamp-self.last[0] > .25
                    or norm(point-self.last[1]) > .25):
                comparison.align = Alignment()
                comparison.heading = Heading()
                comparison.mount = HeadMount()
                comparison.models.clear()
                self.epoch = epoch
                self.first = point
            self.last = stamp, point
            self.count += 1
            if self.count == 1:
                print('Tracked headset position received', flush=True)
            if not self.moving and self.count >= 30 and norm(point-self.first) > .05:
                print('Tracked headset moved over 5 cm', flush=True)
                self.moving = True
        return self.last[1] if self.last and 0 <= t-self.last[0] < .05 else None


def run(motion, quest, output, ids, live=False, probe=None, headset=None):
    with motion.open() as src, output.open('x') as dst:
        comp = Comparison(ids, dst, headset)
        head = Head(quest)
        frame, stamp = {}, None
        last = time.monotonic()
        previous = None
        while True:
            for line in lines(src):
                key, sample = Sample.parse(line)
                if stamp is not None and stamp != sample.t:
                    comp.frame(stamp, frame, head.read(stamp, comp))
                    state = (comp.hip, comp.align.matrix is not None)
                    if state != previous:
                        print('Hip, aligned:', state, flush=True)
                        previous = state
                    frame = {}
                frame[key] = sample
                stamp = sample.t
                last = time.monotonic()
            dst.flush()
            if not live:
                break
            if time.monotonic()-last > 5:
                if subprocess.run(['pgrep','-x','wivrn-server'], stdout=subprocess.DEVNULL).returncode != 0:
                    break
                last = time.monotonic()
            if probe:
                probe()
            time.sleep(.08)
        if frame:
            comp.frame(stamp, frame, head.read(stamp, comp))
        head.stream.close()
        print('Tracked Quest samples:', head.count, 'movement verified:', head.moving, flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('config', type=Path)
    parser.add_argument('--replay', type=Path)
    args = parser.parse_args()
    cfg = json.loads(args.config.read_text())
    ids = cfg['tundras']
    headset = cfg.get('headset_tracker')
    if len(set(ids)) != 3:
        raise ValueError('Three unique Tundras required')
    os.umask(0o077)
    if args.replay:
        run(args.replay, Path(str(args.replay)+'.quest.csv'), Path(str(args.replay)+'.replay.csv'), ids, headset=headset)
        return
    directory = Path(cfg['directory'])
    print('Waiting for next WiVRn motion capture', flush=True)
    while True:
        files = sorted(p for p in directory.glob('*.lhraw.motion.csv') if p.stat().st_mtime >= cfg['armed'])
        if files:
            break
        time.sleep(.5)
    motion = files[0]
    quest = Path(str(motion)+'.quest.csv')
    output = Path(str(motion)+'.estimates.csv')
    print('Comparing', motion, flush=True)
    child = None
    attempts = 0
    retry = 0

    def probe():
        nonlocal child, attempts, retry
        if child and child.poll() is None:
            return
        if time.monotonic() < retry or attempts >= 5:
            return
        attempts += 1
        retry = time.monotonic()+5
        env = dict(os.environ, XR_RUNTIME_JSON=cfg['runtime'])
        child = subprocess.Popen([cfg['probe'], '86400'], stdout=stream, env=env)

    with quest.open('x') as stream:
        try:
            probe()
            run(motion, quest, output, ids, True, probe, headset)
        finally:
            if child and child.poll() is None:
                child.terminate()
                child.wait(timeout=5)


if __name__ == '__main__':
    main()
