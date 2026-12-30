#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
"""What every mode looks like, from its own test signals: writes core/src/engine/sig_likeness_gen.cpp.

  recog_bench --seed 101 --skip 0.4 --snr 25,20,14,10,7,5 --features a.feat      (several seeds and skips)
  recog_bench --field --seed 201 --trials 6 --snr 25,17,10,6 --features a.field.feat   (names with "field": the harsh conditions, levels of their own)
  fit_likeness.py OUT.cpp a.feat b.feat ... [--check c.feat ...]                 (--check: other seeds; prints how often it is right)

For each mode and each of three signal levels, and for two levels under field conditions: how often each feature is there, its median and its spread (never narrower than kTol, what a
real transmitter or another message may differ by), and how often each modulation class is reported."""
import sys, collections
import numpy as np

# the smallest spread believed of each feature, in the unit of featureVector(); log2 for frequencies and times (0.03 is 2 %)
PROFILE = 33
TOL = [.06,.12,.12,.10,.15,.20,.05,3, 4,4,4,4, .01,4,.10,.3,.30, .01,.02,5,.05,.3,.3, .3,.04,.10,.12, .1,.1,.1,.5] 
TOL = TOL[:30] + [.5] + [1.5] * 12 + [.12,.15,.02,4,.02,4,.05,4,.05,.12,1.5,1,.3]
WEIGHT = np.array([1.0] * 31 + [0.35] * 12 + [1.0] * 13)
BINS = ((13, 99, 0), (8, 13, 0), (0, 8, 0), (13, 99, 1), (0, 13, 1))      # signal levels, dB, and whether under field conditions
MODS = 16

def load(paths):
    rows = []
    for p in paths:
        field = int('field' in p.rsplit('/', 1)[-1])
        for l in open(p):
            c = l.rstrip('\n').split(',')
            v = np.array([float(x) for x in c[5:]], dtype=np.float32)
            rules = {}
            for r in c[4].split(';'):
                if r:
                    k, s = r.rsplit(':', 1); rules[k] = max(rules.get(k, 0), float(s))
            if np.isnan(v[0]): continue          # nothing was measured there
            rows.append((c[0] + '/' + c[1], float(c[2]), int(c[3]), rules, v, field))
    return rows

def fit(rows):
    F = len(TOL)
    allv = np.array([r[4][:F] for r in rows]); rng = np.nanpercentile(allv, 97, axis=0) - np.nanpercentile(allv, 3, axis=0)
    rng = np.maximum(rng, np.array(TOL) * 6)
    groups = collections.defaultdict(list)
    for r in rows:
        for b, (lo, hi, field) in enumerate(BINS):
            if lo <= r[1] < hi and r[5] == field: groups[(r[0], b)].append(r)
    protos = []
    for (m, b), g in sorted(groups.items()):
        w = np.array([1.0 / r[2] for r in g]); X = np.array([r[4][:F] for r in g]); have = ~np.isnan(X)
        pres = (0.5 + (w[:, None] * have).sum(0)) / (1 + w.sum())
        mu = np.zeros(F); sd = np.array(TOL) * 2.0
        for j in range(F):
            x = X[have[:, j], j]; ww = w[have[:, j]]
            if len(x):
                o = np.argsort(x); cw = np.cumsum(ww[o]); mu[j] = x[o][np.searchsorted(cw, cw[-1] / 2)]
                d = np.abs(x - mu[j]); o = np.argsort(d); cw = np.cumsum(ww[o])
                sd[j] = max(TOL[j], 1.3 * d[o][min(len(d) - 1, np.searchsorted(cw, 0.7 * cw[-1]))])
        mc = np.full(MODS, 0.3 / MODS * 1.0); 
        for r, q in zip(g, w): mc[int(r[4][F])] += q
        protos.append((m, b, pres, mu, sd, mc / mc.sum()))
    return protos, rng

def quant(protos):   # what the C++ table keeps
    q = []
    for m, b, pres, mu, sd, mc in protos:
        q.append((m, b, np.round(np.clip(pres, .02, .98) * 100) / 100, np.array([float('%.4g' % x) for x in mu]), np.array([float('%.2g' % x) for x in sd]), np.round(np.clip(mc, .01, 1) * 100) / 100))
    return q

OUT = 0.12
def loglik(protos, rng, V):
    """per region and mode: the best of the mode's levels"""
    F = len(TOL); X = V[:, :F]; have = ~np.isnan(X); X0 = np.where(have, X, 0); md = V[:, F].astype(int)
    names = sorted({p[0] for p in protos}); ix = {n: i for i, n in enumerate(names)}
    L = np.full((len(V), len(names)), -1e9)
    for m, b, pres, mu, sd, mc in protos:
        g = (1 - OUT) * np.exp(-0.5 * ((X0 - mu) / sd) ** 2) / (sd * 2.5066) + OUT / rng
        ll = np.where(have, np.log(pres) + np.log(g * rng), np.log(1 - pres)) @ WEIGHT + 2 * np.log(mc[md])
        L[:, ix[m]] = np.maximum(L[:, ix[m]], ll)
    return names, L

LAM, T, G = 0.7, 25.0, 60.0      # sig_likeness.cpp has the same numbers
def refs(protos, rng, rows):          # how well a mode's own regions fit it: the median
    names, L = loglik(protos, rng, np.array([r[4] for r in rows])); d = collections.defaultdict(list)
    for r, l in zip(rows, L):
        if r[0] in names: d[r[0]].append(l[names.index(r[0])])
    return {n: float(np.median(v)) for n, v in d.items()}

def report(protos, rng, ref, rows, without=False):
    """the C++ ranking on these regions; without: the true mode is not in the table, so every name is wrong"""
    names, L = loglik(protos, rng, np.array([r[4] for r in rows])); D = []; miss = collections.Counter()
    for i, r in enumerate(rows):
        l = L[i].copy()
        if without: l[[n == r[0] for n in names]] = -1e9
        top = l.max(); good = min(1.0, max(0.0, 1 + (top - ref[names[int(l.argmax())]]) / G))
        s = {n: (1 - LAM * good) * r[3].get(n, 0) + LAM * 100 * good * max(0.0, 1 - (top - l[j]) / T) for j, n in enumerate(names) if l[j] > -1e8}
        o = sorted(s, key=lambda n: -s[n]); ok = [n == r[0] or (r[0].endswith('/') and n.split('/')[0] == r[0][:-1]) for n in o[:3]]
        if not ok[0]: miss[(r[0], o[0])] += 1 / r[2]
        D.append((s[o[0]] / 100, (s[o[0]] - s[o[1]]) / 100, 1.0 * (ok[0] and not without), 1.0 * any(ok), 1 / r[2], r[1], good, r[5]))
    return np.array(D), miss

def logistic(D, w):                   # confidence = 1 / (1 + exp(-(b0 + b1 score + b3 margin + b4 good)))
    X = np.column_stack([np.ones(len(D)), D[:, 0], D[:, 1], D[:, 6]]); b = np.zeros(4)
    for _ in range(50):
        p = 1 / (1 + np.exp(-X @ b)); W = w * p * (1 - p) + 1e-9
        b += np.linalg.solve((X * W[:, None]).T @ X + 1e-3 * np.eye(4), X.T @ (w * (D[:, 2] - p)))
    return b, 1 / (1 + np.exp(-X @ b))

def write(path, protos, rng, ref):
    g = lambda x: ('%.4g' % x).replace('e+0', 'e')
    with open(path, 'w') as f:
        f.write('// SPDX-License-Identifier: GPL-3.0-or-later\n// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors\n\n'
                '// Generated by tools/fit_likeness.py (do not edit): what each mode measured like on its own test signals (sig_likeness.h).\n'
                '#include "sig_likeness.h"\n\nnamespace dect2 {\nnamespace sigid {\n\nconst float kLikeRange[kLikeFeatures] = {')
        f.write(','.join(g(x) for x in rng) + '};\nconst float kLikeWeight[kLikeFeatures] = {' + ','.join(g(x) for x in WEIGHT) + '};\nconst Likeness kLikeness[] = {\n')
        for m, b, pres, mu, sd, mc in protos:
            a, c = m.split('/'); arr = lambda v: '{' + ','.join(g(x) for x in v) + '}'
            f.write('{"%s","%s",%s,%s,%s,%s,%s},\n' % (a, c, g(ref.get(m, 0)), arr(np.round(pres * 100)), arr(mu), arr(sd), arr(np.round(mc * 100))))
        f.write('};\nconst int kLikenessCount = (int)(sizeof kLikeness / sizeof *kLikeness);\n\n} // namespace sigid\n} // namespace dect2\n')

if __name__ == '__main__':
    a = sys.argv[1:]; k = a.index('--check') if '--check' in a else len(a)
    train = load(a[1:k]); protos, rng = fit(train); protos = quant(protos); rng = np.array([float('%.4g' % x) for x in rng]); ref = refs(protos, rng, train)
    write(a[0], protos, rng, ref)
    if k < len(a):
        chk = load(a[k + 1:]); D, miss = report(protos, rng, ref, chk); U, _ = report(protos, rng, ref, chk, True)
        A = np.vstack([D, U]); b, p = logistic(A, np.concatenate([D[:, 4], 0.3 * U[:, 4]]))
        print('confidence: %.2f %+.2f score %+.2f margin %+.2f good' % tuple(b))
        for field, x in sorted(set(zip(D[:, 7], D[:, 5])), key=lambda k: (k[0], -k[1])):
            q = (D[:, 5] == x) & (D[:, 7] == field); w = D[q, 4]; c = p[:len(D)][q]; r = D[q, 2]
            print(('field ' if field else 'clean ') + '%g dB: first %.0f three %.0f of %.0f; under 0.3 %.0f; from 0.8 %.0f of them wrong %.1f; from 0.9 %.0f wrong %.1f' % (x, (w * r).sum(), (w * D[q, 3]).sum(), w.sum(),
                  w[c < .3].sum(), w[c >= .8].sum(), (w * (1 - r))[c >= .8].sum(), w[c >= .9].sum(), (w * (1 - r))[c >= .9].sum()))
        u = p[len(D):]; print('mode not in the table: named %.0f %%, from 0.8 %.1f %%, from 0.9 %.1f %%' % tuple(100 * (u >= t).mean() for t in (.3, .8, .9)))
        print(', '.join('%s>%s %.1f' % (*m, n) for m, n in miss.most_common(22)))
