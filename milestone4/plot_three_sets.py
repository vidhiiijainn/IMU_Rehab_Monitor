import sys, types
sys.path.insert(0, '/home/user/plotwork/code')
import offline_analysis as OA, processing as P
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
args = types.SimpleNamespace(upper=P.REP_UPPER_DEG, lower=P.REP_LOWER_DEG, min_gap=P.MIN_REP_GAP_S,
                             partial=P.PARTIAL_PEAK_DEG, rushed=P.RUSHED_DPS)
D = '/mnt/user-data/uploads/rehab_monitor/recordings/'
sets = [('Normal', 'curl_normal.csv', '#257de0'),
        ('Partial', 'curl_partial.csv', '#f47230'),
        ('Fast', 'curl_fast.csv', '#00b894')]
plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 10})
fig, ax = plt.subplots(figsize=(10, 4.4), dpi=200)
ink, ink2, grid = '#1f1f1f', '#6b6b6b', '#e6e6e6'
for name, fn, col in sets:
    t, raw, filt = OA.angle_series(D + fn, 'A', 5.0)
    reps = OA.count_reps(t, filt, args)
    kept = reps[:10]
    rom = sum(r.rom_deg for r in kept) / len(kept)
    dur = sum(r.duration_s for r in kept) / len(kept)
    note = ' (all flagged rushed)' if name == 'Fast' else ''
    ax.plot(t, filt, color=col, lw=2, zorder=3,
            label=f'{name}: {len(kept)} reps{note}, mean ROM {rom:.0f}°, {dur:.2f} s/rep')
    for r in reps:
        extra = r.number > 10
        ax.plot(r.t_peak, r.peak_deg, 'o', ms=6, mfc='white' if (r.partial or extra) else col,
                mec=col, mew=1.8, zorder=4)
        if extra:
            ax.annotate('extra rep\n(not counted)', (r.t_peak, r.peak_deg), xytext=(0, 10),
                        textcoords='offset points', ha='center', fontsize=8, color=ink2)
    print(name, len(reps), [round(r.peak_deg) for r in reps])
for y, lab in [(P.PARTIAL_PEAK_DEG, f'partial if top < {P.PARTIAL_PEAK_DEG:g}°'),
               (P.REP_UPPER_DEG, f'rep start > {P.REP_UPPER_DEG:g}°'),
               (P.REP_LOWER_DEG, f'rep finish < {P.REP_LOWER_DEG:g}°')]:
    ax.axhline(y, color=ink2, lw=0.9, ls='--', zorder=2)
    ax.text(0.995, y + 1, lab, transform=ax.get_yaxis_transform(), ha='right', va='bottom', fontsize=8, color=ink2, zorder=5, bbox=dict(fc='white', ec='none', pad=1.5, alpha=0.9))
ax.set_xlabel('time from start of set [s]', color=ink)
ax.set_ylabel('elbow angle from neutral [°]', color=ink)
ax.set_title('Elbow curls, three sets (sensor A, 5 Hz low-pass). Hollow markers = flagged partial',
             loc='left', fontsize=11, color=ink)
ax.grid(axis='y', color=grid, lw=0.8); ax.set_axisbelow(True)
for s in ['top', 'right']: ax.spines[s].set_visible(False)
for s in ['left', 'bottom']: ax.spines[s].set_color('#bdbdbd')
ax.tick_params(colors=ink2)
ax.set_xlim(0, 28.5); ax.set_ylim(-5, 115)
ax.legend(loc='upper left', frameon=False, fontsize=9, ncol=1)
fig.tight_layout()
fig.savefig(sys.argv[1])
