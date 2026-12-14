import sys, math, json, statistics as st, types
from unittest import mock
qt=types.ModuleType('pyqtgraph.Qt'); qt.QtCore=qt.QtGui=qt.QtWidgets=mock.MagicMock()
class _W: pass
qt.QtWidgets.QWidget=_W
sys.modules['pyqtgraph']=types.ModuleType('pyqtgraph'); sys.modules['pyqtgraph.Qt']=qt
sys.path.insert(0, '/mnt/project-files/rehab_monitor')
import numpy as np
import offline_analysis as OA
from processing import RepCounter, LowPassFilter
from digital_twin import ElbowMotionTracker
import pandas as pd

def load(path):
    df = pd.read_csv(path, comment='#')
    return df[df.sensor=='A'].reset_index(drop=True), df[df.sensor=='B'].reset_index(drop=True)

out = {}
for name, path in [('test1','/mnt/project-files/rehab_monitor/recordings/2026-12-10_15-23-24_test1.csv'),
                   ('test2','/mnt/project-files/rehab_monitor/recordings/2026-12-10_15-29-05_test2.csv')]:
    tA, rawA, fA = OA.angle_series(path, 'A', 5.0)
    tB, rawB, fB = OA.angle_series(path, 'B', 5.0)
    A, B = load(path)
    # twin: pair each forearm(A) sample with newest upper(B) sample by t_s (<=50ms)
    tr = ElbowMotionTracker()
    qa = A[['qw','qx','qy','qz']].values; qb = B[['qw','qx','qy','qz']].values
    ta = A.t_s.values; tb = B.t_s.values
    ib = 0; twin_t=[]; twin=[]; events=[]
    for i in range(len(ta)):
        while ib+1 < len(tb) and tb[ib+1] <= ta[i]: ib += 1
        if abs(tb[ib]-ta[i]) > 0.05: continue
        if tr.reference is None: tr.calibrate(qb[ib], qa[i])
        ang, ev = tr.update(qb[ib], qa[i])
        twin_t.append(ta[i]); twin.append(ang)
        if ev: events.append((ta[i], ev))
    twin_t = np.array(twin_t); twin = np.array(twin)
    # also rep counter on twin angle (filtered) for peaks
    lp = LowPassFilter(5.0); twf = np.array([lp.step(x) if hasattr(lp,'step') else lp(x) for x in twin]) if False else None
    rc = RepCounter()
    for ti, a in zip(tA, fA): rc.update(ti, a)
    repsA = rc.reps
    # A t (device) vs t_s: use t_s for alignment: map A device time to t_s offset
    offA = A.t_s.values[0] - 0  # tA starts at 0 = first A row
    # per-rep twin peak and tilt peak within window [t_start, t_end] (convert tA to t_s by adding offset ~ use t_s directly)
    tA_s = A.t_s.values
    fA = np.array(fA); fB = np.array(fB)
    twin_peaks=[]; tilt_peaks=[]; b_max=[]
    for r in repsA:
        m = (tA_s >= tA_s[0]+r.t_start-0.3) & (tA_s <= tA_s[0]+r.t_end+0.3)
        lo, hi = tA_s[0]+r.t_start-0.3, tA_s[0]+r.t_end+0.3
        mt = (twin_t>=lo)&(twin_t<=hi)
        twin_peaks.append(float(twin[mt].max())); tilt_peaks.append(r.peak_deg)
        mb = (B.t_s.values>=lo)&(B.t_s.values<=hi)
        b_max.append(float(fB[mb].max()))
    nrep_twin = sum(1 for _,e in events if e=='extension')
    # twin minus tilt over whole recording (interp tilt at twin times)
    tilt_i = np.interp(twin_t, tA_s, fA)
    d = twin - tilt_i
    def ms(x): return (float(np.mean(x)), float(np.std(x, ddof=1)))
    out[name] = dict(nA=len(tA), nB=len(tB), dur=float(tA[-1]),
        reps_single=len(repsA), flags=[('P' if r.partial else '')+('R' if r.rushed else '') for r in repsA],
        reps_twin=nrep_twin, twin_peak=ms(twin_peaks), tilt_peak=ms(tilt_peaks),
        rom=ms([r.rom_deg for r in repsA]), dur_rep=ms([r.duration_s for r in repsA]),
        speed=ms([r.speed_dps for r in repsA]), peakdiff=ms(np.array(twin_peaks)-np.array(tilt_peaks)),
        bmax=(min(b_max), max(b_max)), diff_mean=float(d.mean()), diff_rms=float(np.sqrt((d**2).mean())), diff_max=float(np.abs(d).max()),
        twin_peaks=twin_peaks, tilt_peaks=tilt_peaks)
    np.savez(f'/tmp/work/{name}.npz', twin_t=twin_t, twin=twin, tA=tA_s, fA=fA, tB=B.t_s.values, fB=fB,
             rep_t=[tA_s[0]+r.t_peak for r in repsA], rep_peak=[r.peak_deg for r in repsA])
json.dump(out, open("/tmp/work/stats.json","w"))
# fatigue + per-rep speeds for trials 5-6
import processing as PR
extra={}
for name, path in [('test1','/mnt/project-files/rehab_monitor/recordings/2026-12-10_15-23-24_test1.csv'),
                   ('test2','/mnt/project-files/rehab_monitor/recordings/2026-12-10_15-29-05_test2.csv')]:
    tA, rawA, fA = OA.angle_series(path, 'A', 5.0)
    rc = RepCounter()
    for ti,a in zip(tA,fA): rc.update(ti,a)
    ft = PR.fatigue_trend(rc.reps)
    extra[name]=dict(speeds=[r.speed_dps for r in rc.reps], fatigue=str(ft))
json.dump(extra, open('/tmp/work/extra.json','w'))
