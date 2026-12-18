"""Compare native-rate and partial-visibility models on a completed recording."""
import argparse
import csv
import json
import os
from pathlib import Path
import numpy as np
from body_prediction import Body, HeadMount, Reference, bounded
from foot_tracking import Contact, Profile, partial
from position_compare import Sample, rotation


def load_columns(path, ids, index):
    def rows():
        with path.open() as f:
            for line in f:
                values = line.rstrip().split(',')
                if values[index] in ids:
                    values[index] = str(ids.index(values[index]))
                    yield ','.join(values)
    data = np.loadtxt(rows(), delimiter=',', ndmin=2)
    if not len(data) or not np.isfinite(data).all():
        raise ValueError(f'Empty or nonfinite trace in {path}')
    return {key:data[data[:,index] == i] for i,key in enumerate(ids)}


def observation(row):
    return Sample(row[0],row[2],bool(row[3]),bool(row[4]),row[5:8],row[8:11],
                  rotation(row[11:15]),rotation(row[15:19]),row[19:22],row[22])


def align_raw(motion, raw):
    if not len(raw) or np.any(np.diff(raw[:,2]) < 0) or np.any(np.diff(motion[:,0]) < 0):
        raise ValueError('Missing or nonmonotonic device clock')
    ix = np.searchsorted(raw[:,2],motion[:,2]-1e-6).clip(0,len(raw)-1)
    valid = motion[:,3] == 1
    aligned = raw[ix[valid]]
    for a,b in [(aligned[:,2],motion[valid,2]),(aligned[:,4:11],motion[valid,15:22])]:
        if not np.allclose(a,b,atol=1e-6,rtol=0):
            raise ValueError('Raw samples do not match the motion capture. Check session and profiles.')
    return ix


class Window:
    """Freeze all target optical inputs at one anchor."""
    def __init__(self, key, profile, s, head, matrix, trusted, peers, cursor):
        self.key, self.profile = key, profile
        self.anchor = s
        self.initial = peers
        self.cursor = cursor
        foot = profile.feet.get(key)
        self.contact = Contact(foot,s) if foot and trusted else None
        self.model = Body(s,head,matrix,foot.leg if foot else None,trusted)
        self.point = self.model.point
        self.last_t = s.t
        self.peer_time = s.t
        self.correction = np.zeros(3)

    def step(self, s, head, raw, end, pelvis=None, turn=None):
        if not s.ready or end < self.cursor or s.t-self.last_t > .06:
            return False
        for i in range(self.cursor+1,end+1):
            x = raw[i]
            # Device clock determines the integral. Interpolate host time only
            # to place the cutoff within this already-received batch.
            t = s.t-(s.device-x[2])
            u = Sample(t,x[2],bool(x[3]),False,None,None,None,rotation(x[4:8]),x[8:11],x[11])
            if not self.model.step(u,head,pelvis,turn):
                return False
            self.point = self.model.point
            if self.contact:
                self.point = self.contact.step(u)
        self.last_t, self.cursor = s.t,end
        return True

    def result(self, t, peers):
        mode = self.contact.state if self.contact else 'free'
        inertial = self.model.foot or self.model.bridge
        locked = mode!='free' or inertial.still or not self.model.trusted
        assisted = partial(self.point,self.anchor.p,self.key,self.profile,peers,
                           self.initial,t-self.anchor.t,locked)
        # A visible peer can disappear in a single frame. Limit both entry
        # and release speed so changing visibility cannot teleport a foot.
        self.correction += bounded(assisted-self.point-self.correction,
                                   .45*max(0., t-self.peer_time))
        self.peer_time = t
        return mode, self.model.bridge.point, self.model.point, self.point, self.point+self.correction


def head_at(trace, t):
    i = trace[:,0].searchsorted(t,side='right')-1
    if i < 0 or t-trace[i,0] > .05 or not trace[i,5]:
        return None
    return trace[i,2:5]


def run(config, motion, estimates, samples, dest, start, end):
    ids = config['tundras']
    mount_id = config['headset_tracker']
    if len(set(ids+[mount_id])) != 4 or len(ids) != 3:
        raise ValueError('Expected three distinct body trackers and one headset tracker')
    traces = load_columns(motion, ids+[mount_id], 1)
    if any(not len(trace) for trace in traces.values()):
        raise ValueError('Configured body or headset tracker missing from capture')
    raw = load_columns(samples,ids,0)
    quest = np.loadtxt(str(motion)+'.quest.csv', delimiter=',')
    indices = {k:align_raw(traces[k],raw[k]) for k in ids}
    zero = min(x[0,0] for x in traces.values())
    start, end = zero+start, zero+end
    if not zero < start < end or end > quest[-1,0] or start < quest[0,0]:
        raise ValueError('Select a calibration prefix and a subsequent evaluation period')
    # Use only roles observed before the split, and only timestamps (not
    # reference positions) from the baseline during evaluation.
    hip = None
    anchors = {k:set() for k in ids}
    with estimates.open() as f:
        for row in csv.DictReader(f):
            t,key = float(row['host_s']),row['serial']
            if t < start and row['role']=='hip':
                hip = key
            if key in anchors and start <= t < end and float(row['age_s']) == 0:
                anchors[key].add(t)
    if hip not in ids or not all(anchors.values()):
        raise ValueError('Need standing calibration and baseline windows from the same recording')
    training = {k:traces[k][traces[k][:,0]<start] for k in ids}
    profile = Profile.learn(training,hip)
    headset = traces[mount_id]
    epoch = quest[quest[:,0].searchsorted(start,side='right')-1,1]
    if np.any(quest[(quest[:,0]>=start)&(quest[:,0]<end),1]!=epoch):
        raise ValueError('Choose a single Quest epoch so a reset cannot contaminate the comparison')
    first = quest[quest[:,1]==epoch,0][0]
    mount = HeadMount()
    for row in headset[(headset[:,0]>=first)&(headset[:,0]<start)]:
        mount.add(observation(row),head_at(quest,row[0]))
    if mount.matrix is None:
        raise ValueError('Need paired headset motion after the last reset in the calibration prefix')
    dest.mkdir(mode=0o700,parents=True,exist_ok=False)
    meta = dict(hip=hip, hip_height=profile.height, stance_width=profile.width,
                calibration_end=start, headset_offset=mount.lever.tolist(), yaw=mount.matrix.tolist(),
                feet={k:dict(floor=f.leg.floor, link=f.leg.length, lateral=f.leg.offset.tolist(),
                             neutral=f.neutral.tolist(), pivot=None if f.pivot is None else f.pivot.tolist())
                      for k,f in profile.feet.items()})
    (dest/'profile.json').write_text(json.dumps(meta,indent=2))
    keys = [hip,*profile.feet]
    stamps = np.unique(np.concatenate([x[(x[:,0]>=start)&(x[:,0]<end),0] for x in (traces[k] for k in keys)]))
    lookup = {k:traces[k][:,0].searchsorted(stamps) for k in keys}
    refs = {k:Reference() for k in keys}
    windows, previous, gaps = {}, {}, {}
    with (dest/'predictions.csv').open('x') as out, (dest/'outages.csv').open('x') as lost:
        writer, returns = csv.writer(out), csv.writer(lost)
        for w in [writer,returns]:
            w.writerow(['time','serial','age','quality','contact','peers']+
                       [name+'_'+axis for name in ('lh','hold','bridge','body','contact','partial') for axis in 'xyz'])
        def emit(w, model, s, peers):
            mode,*predictions = model.result(s.t,peers)
            line = [s.t,model.key,s.t-model.anchor.t,flags[model.key],mode,len(peers)]
            for point in (s.p if s.light else None,model.anchor.p,*predictions):
                line.extend(['']*3 if point is None else point.round(6))
            w.writerow(line)
        for j,t in enumerate(stamps):
            head = head_at(quest,t)
            observations, cursors, flags = {}, {}, {}
            for k in keys:
                i = lookup[k][j]
                if i >= len(traces[k]) or traces[k][i,0]!=t:
                    windows.pop(k,None)
                    gaps.pop(k,None)
                    previous.pop(k,None)
                    continue
                s = observations[k] = observation(traces[k][i])
                cursors[k] = indices[k][i]
                flags[k] = refs[k].check(s,profile.feet[k].leg.floor if k!=hip else None)
            pelvis = turn = None
            for k,s in observations.items():
                peers = {p:o for p,o in observations.items() if p!=k and flags[p]=='ok'}
                if t in anchors[k] and s.ready and s.light:
                    windows[k] = Window(k,profile,s,head,mount.matrix,flags[k]=='ok',peers,cursors[k])
                win = windows.get(k)
                if win and t-win.anchor.t < 3:
                    # Simultaneous loss cannot use a pelvis re-anchored after this foot.
                    joint = pelvis if pelvis is not None and windows[hip].anchor.t<=win.anchor.t else None
                    if win.step(s,head,raw[k],cursors[k],joint,turn):
                        emit(writer,win,s,peers)
                        if k==hip:
                            pelvis = win.point
                            turn = win.model.bridge.frame@s.imu@profile.pelvis_origin
                    else:
                        del windows[k]
                # Real gaps get fresh anchors. Use no optical target updates,
                # even on the first returning frame before scoring it.
                if not s.light and k in previous:
                    gaps[k] = Window(k,profile,*previous.pop(k))
                if k in gaps:
                    gap = gaps[k]
                    ok = t-gap.anchor.t<=3 and gap.step(s,head,raw[k],cursors[k])
                    if s.light and ok and t-gap.anchor.t>.10:
                        emit(returns,gap,s,peers)
                    if not ok or s.light:
                        del gaps[k]
                if s.light and s.ready:
                    previous[k] = (s,head,mount.matrix,flags[k]=='ok',peers,cursors[k])
                else:
                    previous.pop(k,None)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ('config','motion','estimates','samples','dest'):
        parser.add_argument(arg,type=Path)
    parser.add_argument('--start',required=True,type=float,help='seconds from motion start, after calibration')
    parser.add_argument('--end',required=True,type=float)
    args = parser.parse_args()
    os.umask(0o077)
    run(json.loads(args.config.read_text()),args.motion,args.estimates,args.samples,args.dest,args.start,args.end)
