#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
"""What every mode looks like, from its own test signals: writes core/src/engine/sig_likeness_gen.cpp.

  recog_bench --seed 101 --skip 0.4 --snr 21,14,10,6 --features a.feat      (several seeds and skips)
  recog_bench --vary 1 --trials 28 --snr 20,12,6 --features a.feat   (another station in every case; the file itself says which rows are --field)
  recog_bench --field --seed 201 --trials 6 --snr 21,14,10,6 --features a.field.feat   (names with "field": the harsh conditions, levels of their own)
  fit_likeness.py OUT.cpp a.feat b.feat ... [--check c.feat ...]                 (--check: other seeds; prints how often it is right)

For each mode and each of four signal levels, clean and under field conditions, up to five kinds of station (rows): how often each feature is there, its median and its spread (never narrower than kTol, what a
real transmitter or another message may differ by), and how often each modulation class is reported.
What each feature counts is learned: the table of one half of the regions names the other half, and the weights are those of the best answers
(softmax over the modes, held near START). The final table then has all regions."""
import sys, collections
import numpy as np

# the smallest spread believed of each feature, in the unit of featureVector(); log2 for frequencies and times (0.03 is 2 %)
PROFILE = 33
TOL = [.06,.12,.12,.10,.15,.20,.05,3, 4,4,4,4, .01,4,.10,.3,.30, .01,.02,5,.05,.3,.3, .3,.04,.10,.12, .1,.1,.1,.5] 
TOL = TOL[:30] + [.5] + [1.5] * 12 + [.12,.15,.02,4,.02,4,.05,4,.05,.12,1.5,1,.3] + [1.5]
WEIGHT = np.array([1.0] * 31 + [0.35] * 12 + [1.0] * 14)
START = 0.4 * np.concatenate([WEIGHT, WEIGHT, [2.0], [11.0]])      # where learn() starts: found or not, value, modulation class, the rules' score / 100
BINS = tuple((lo, hi, f) for f in (0, 1) for lo, hi in ((18, 99), (12, 18), (8, 12), (0, 8)))      # signal levels, dB, and whether under field conditions
MODS = 16

def load(paths):
    rows = []
    for p in paths:
        field = int('field' in p.rsplit('/', 1)[-1])
        for l in open(p):
            c = l.rstrip('\n').split(',')
            f, at = field, 5
            if c[5][:1] == 's': f, at = int(c[6][1:]), 7      # recog_bench --vary: the setting, and f1 under field conditions
            v = np.array([float(x) for x in c[at:]], dtype=np.float32)
            rules = {}
            for r in c[4].split(';'):
                if r:
                    k, s = r.rsplit(':', 1); rules[k] = max(rules.get(k, 0), float(s))
            if np.isnan(v[0]): continue          # nothing was measured there
            rows.append((c[0] + '/' + c[1], float(c[2]), int(c[3]), rules, v, f))
    return rows

def station(g):
    """a row of the table: how often each feature is there, its median and spread, and the modulation classes, of these regions"""
    F = len(TOL); w = np.array([1.0 / r[2] for r in g]); X = np.array([r[4][:F] for r in g]); have = ~np.isnan(X)
    pres = (0.5 + (w[:, None] * have).sum(0)) / (1 + w.sum()); mu = np.zeros(F); sd = np.array(TOL) * 2.0
    for j in range(F):
        x = X[have[:, j], j]; ww = w[have[:, j]]
        if len(x):
            o = np.argsort(x); cw = np.cumsum(ww[o]); mu[j] = x[o][np.searchsorted(cw, cw[-1] / 2)]
            d = np.abs(x - mu[j]); o = np.argsort(d); cw = np.cumsum(ww[o])
            sd[j] = max(TOL[j], 1.3 * d[o][min(len(d) - 1, np.searchsorted(cw, 0.7 * cw[-1]))])
    mc = np.full(MODS, 0.3 / MODS)
    for r, q in zip(g, w): mc[int(r[4][F])] += q
    return pres, mu, sd, mc / mc.sum()

ROWS, CASES, GAIN = 5, 3, 0.4      # a mode has up to ROWS kinds of station per level, each of at least CASES cases; one more must bring GAIN of log-likelihood per region
def fit(rows):
    F = len(TOL); tol = np.array(TOL)
    allv = np.array([r[4][:F] for r in rows]); rng = np.nanpercentile(allv, 97, axis=0) - np.nanpercentile(allv, 3, axis=0)
    rng = np.maximum(rng, tol * 6)
    def score(p, V):
        (_, a, d, c), = terms([('', 0) + p], rng, V); return a @ START[:F] + d @ START[F:2 * F] + START[2 * F] * c
    groups = collections.defaultdict(list)
    for r in rows:
        for b, (lo, hi, field) in enumerate(BINS):
            if lo <= r[1] < hi and r[5] == field: groups[(r[0], b)].append(r)
    protos = []
    for (m, b), g in sorted(groups.items()):
        V = np.array([r[4] for r in g]); q = np.array([1.0 / r[2] for r in g]); P = [station(g)]; best = score(P[0], V)
        while len(P) < ROWS and q.sum() >= 2 * CASES:
            seed = V[np.argsort(best)[int(.12 * len(best))]]                 # a region the rows so far fit badly, and the ones like it, start another row
            far = [np.nansum(np.minimum(3, np.abs(seed[:F] - v[:F]) / tol / 2)) + 4 * np.sum(np.isnan(seed[:F]) != np.isnan(v[:F])) for v in V]
            near = np.argsort(far); near = near[:np.searchsorted(np.cumsum(q[near]), CASES) + 1]
            new = P + [station([g[i] for i in near])]
            for _ in range(5):
                a = np.array([score(p, V) for p in new]).argmax(0)
                if min(q[a == k].sum() for k in range(len(new))) < CASES * .99: new = None; break
                new = [station([g[i] for i in np.nonzero(a == k)[0]]) for k in range(len(new))]
            if new is None: break
            now = np.array([score(p, V) for p in new]).max(0)
            if (q * (now - best)).sum() / q.sum() < GAIN: break
            P, best = new, now
        protos += [(m, b) + p for p in P]
    return protos, rng

def quant(protos):   # what the C++ table keeps
    q = []
    for m, b, pres, mu, sd, mc in protos:
        q.append((m, b, np.round(np.clip(pres, .02, .98) * 100) / 100, np.array([float('%.4g' % x) for x in mu]), np.array([float('%.2g' % x) for x in sd]), np.round(np.clip(mc, .01, 1) * 100) / 100))
    return q

OUT = 0.12
UNKNOWN = 0.5      # how much a stranger counts against a known mode when the confidence is fitted
def terms(protos, rng, V):
    """row by row of the table: the logarithms for being there or not, for the value, and for the modulation class"""
    F = len(TOL); X = V[:, :F]; have = ~np.isnan(X); X0 = np.where(have, X, 0); md = V[:, F].astype(int)
    for m, b, pres, mu, sd, mc in protos:
        g = (1 - OUT) * np.exp(-0.5 * ((X0 - mu) / sd) ** 2) / (sd * 2.5066) * rng + OUT
        yield m, np.where(have, np.log(pres), np.log(1 - pres)), np.where(have, np.log(g), 0), np.log(mc[md])

def loglik(protos, rng, V, w):
    """per region and mode: the best of the mode's levels, and which row of the table that is"""
    F = len(TOL); names = sorted({p[0] for p in protos}); ix = {n: i for i, n in enumerate(names)}
    L = np.full((len(V), len(names)), -1e9); best = np.zeros(L.shape, int)
    for i, (m, a, d, c) in enumerate(terms(protos, rng, V)):
        l = a @ w[:F] + d @ w[F:2 * F] + w[2 * F] * c; j = ix[m]; q = l > L[:, j]; L[q, j] = l[q]; best[q, j] = i
    return names, L, best

def learn(protos, rng, rows, w, near=14, hold=3.0, steps=250):
    F = len(TOL); V = np.array([r[4] for r in rows]); share = np.array([1.0 / r[2] for r in rows]); N = np.arange(len(rows))
    for _ in range(2):          # twice: the modes to tell apart change with the weights
        names, L, best = loglik(protos, rng, V, w); R = np.array([[r[3].get(n, 0) / 100 for n in names] for r in rows]); ix = {n: i for i, n in enumerate(names)}
        S = L + w[-1] * R; S[N, [ix.get(r[0], 0) for r in rows]] += 1e6; C = np.argsort(-S, 1)[:, :near]; of = np.take_along_axis(best, C, 1)   # the true one first
        A = np.zeros((len(V), near, 2 * F + 2), np.float32); A[:, :, -1] = np.take_along_axis(R, C, 1)
        for i, (m, a, d, c) in enumerate(terms(protos, rng, V)):
            n, k = np.nonzero(of == i)
            if len(n): A[n, k, :F] = a[n]; A[n, k, F:2 * F] = d[n]; A[n, k, 2 * F] = c[n]
        W = share * [r[0] in ix for r in rows]; W /= W.sum(); m1 = np.zeros_like(w); m2 = np.zeros_like(w)
        for t in range(1, steps + 1):
            s = A @ w; p = np.exp(s - s.max(1, keepdims=True)); p /= p.sum(1, keepdims=True); q = -p; q[:, 0] += 1
            g = hold / len(rows) * (w - START) - np.einsum('n,nk,nkf->f', W, q, A)
            m1 = .9 * m1 + .1 * g; m2 = .99 * m2 + .01 * g * g; w = np.maximum(0, w - .02 * (m1 / (1 - .9 ** t)) / (np.sqrt(m2 / (1 - .99 ** t)) + 1e-8))
    return np.array([float('%.3g' % x) for x in w])

def halves(rows):               # every other region of each mode and level
    seen = collections.Counter(); out = [], []
    for r in rows: k = (r[0], r[1], r[5]); seen[k] += 1; out[(seen[k] - 1) // r[2] % 2].append(r)
    return out

LAM, T, G = 0.91, 10.0, 24.0      # sig_likeness.cpp has the same numbers
def refs(protos, rng, rows, w):          # how well a mode's own regions fit it: the median
    names, L, _ = loglik(protos, rng, np.array([r[4] for r in rows]), w); d = collections.defaultdict(list)
    for r, l in zip(rows, L):
        if r[0] in names: d[r[0]].append(l[names.index(r[0])])
    return {n: float(np.median(v)) for n, v in d.items()}

def report(protos, rng, ref, rows, w, without=False):
    """the C++ ranking on these regions; without: the true mode is not in the table, so every name is wrong"""
    names, L, _ = loglik(protos, rng, np.array([r[4] for r in rows]), w); D = []; miss = collections.Counter()
    for i, r in enumerate(rows):
        l = L[i].copy()
        if without: l[[n == r[0] for n in names]] = -1e9
        top = l.max(); good = min(1.0, max(0.0, 1 + (top - ref[names[int(l.argmax())]]) / G))
        s = {n: (1 - LAM * good) * r[3].get(n, 0) + LAM * 100 * good * max(0.0, 1 - (top - l[j]) / T) for j, n in enumerate(names) if l[j] > -1e8}
        o = sorted(s, key=lambda n: -s[n]); ok = [n == r[0] or (r[0].endswith('/') and n.split('/')[0] == r[0][:-1]) for n in o[:3]]
        if not ok[0]: miss[(r[0], o[0])] += 1 / r[2]
        D.append((s[o[0]] / 100, (s[o[0]] - s[o[1]]) / 100, 1.0 * (ok[0] and not without), 1.0 * any(ok), 1 / r[2], r[1], good, r[5]))
    return np.array(D), miss

def logistic(D, w):                   # confidence = 1 / (1 + exp(-(b0 + b1 score + b3 margin + b4 good))); a better answer never counts against itself
    X = np.column_stack([np.ones(len(D)), D[:, 0], D[:, 1], D[:, 6]]); keep = [0, 1, 2, 3]
    while True:
        Y = X[:, keep]; b = np.zeros(len(keep))
        for _ in range(50):
            p = 1 / (1 + np.exp(-Y @ b)); W = w * p * (1 - p) + 1e-9
            b += np.linalg.solve((Y * W[:, None]).T @ Y + 1e-3 * np.eye(len(keep)), Y.T @ (w * (D[:, 2] - p)))
        below = [k for k, x in zip(keep, b) if k and x < 0]
        if not below: break
        keep = [k for k in keep if k not in below]
    r = np.zeros(4); r[keep] = b
    return r, 1 / (1 + np.exp(-X @ r))

def write(path, protos, rng, ref, w):
    g = lambda x: ('%.4g' % x).replace('e+0', 'e')
    with open(path, 'w') as f:
        f.write('// SPDX-License-Identifier: GPL-3.0-or-later\n// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors\n\n'
                '// Generated by tools/fit_likeness.py (do not edit): what each mode measured like on its own test signals (sig_likeness.h).\n'
                '#include "sig_likeness.h"\n\nnamespace dect2 {\nnamespace sigid {\n\nconst float kLikeRange[kLikeFeatures] = {')
        f.write(','.join(g(x) for x in rng) + '};\nconst float kLikeFound[kLikeFeatures] = {' + ','.join(g(x) for x in w[:len(TOL)]) + '};\nconst float kLikeWeight[kLikeFeatures] = {' + ','.join(g(x) for x in w[len(TOL):-2]) + '};\nconst float kLikeMods = ' + g(w[-2]) + ';\nconst Likeness kLikeness[] = {\n')
        for m, b, pres, mu, sd, mc in protos:
            a, c = m.split('/'); arr = lambda v: '{' + ','.join(g(x) for x in v) + '}'
            f.write('{"%s","%s",%s,%s,%s,%s,%s},\n' % (a, c, g(ref.get(m, 0)), arr(np.round(pres * 100)), arr(mu), arr(sd), arr(np.round(mc * 100))))
        f.write('};\nconst int kLikenessCount = (int)(sizeof kLikeness / sizeof *kLikeness);\n\n} // namespace sigid\n} // namespace dect2\n')

if __name__ == '__main__':
    a = sys.argv[1:]; k = a.index('--check') if '--check' in a else len(a)
    train = load(a[1:k]); one, two = halves(train); w = learn(*fit(one), two, START); print('the rules count %.2f' % w[-1])
    protos, rng = fit(train); protos = quant(protos); rng = np.array([float('%.4g' % x) for x in rng]); ref = refs(protos, rng, train, w)
    write(a[0], protos, rng, ref, w)
    if k < len(a):
        chk = load(a[k + 1:]); D, miss = report(protos, rng, ref, chk, w); U, _ = report(protos, rng, ref, chk, w, True)
        A = np.vstack([D, U]); b, p = logistic(A, np.concatenate([D[:, 4], UNKNOWN * U[:, 4]]))
        print('confidence: %.2f %+.2f score %+.2f margin %+.2f good' % tuple(b))
        for field, x in sorted(set(zip(D[:, 7], D[:, 5])), key=lambda k: (k[0], -k[1])):
            q = (D[:, 5] == x) & (D[:, 7] == field); w = D[q, 4]; c = p[:len(D)][q]; r = D[q, 2]
            print(('field ' if field else 'clean ') + '%g dB: first %.0f three %.0f of %.0f; under 0.3 %.0f; from 0.8 %.0f of them wrong %.1f; from 0.9 %.0f wrong %.1f' % (x, (w * r).sum(), (w * D[q, 3]).sum(), w.sum(),
                  w[c < .3].sum(), w[c >= .8].sum(), (w * (1 - r))[c >= .8].sum(), w[c >= .9].sum(), (w * (1 - r))[c >= .9].sum()))
        u = p[len(D):]; print('mode not in the table: named %.0f %%, from 0.8 %.1f %%, from 0.9 %.1f %%' % tuple(100 * (u >= t).mean() for t in (.3, .8, .9)))
        print(', '.join('%s>%s %.1f' % (*m, n) for m, n in miss.most_common(22)))
