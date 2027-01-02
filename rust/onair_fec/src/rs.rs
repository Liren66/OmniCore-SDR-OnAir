// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Byte-wise Reed-Solomon codes over GF(256) with generator roots alpha^0 .. alpha^(R-1) (first consecutive root 0), shortened from n = 255:
//! one generic encoder / decoder instantiated for DVB-T RS(204,188) (R = 16), ATSC RS(207,187) (R = 20) and DAB RS(120,110) (R = 10).
//!
//! Encoding and decoding share one polynomial division by the generator, eight bytes of the word at a time with `const` tables (slicing by 8).
//! Decoding: the remainder of the received word (zero exactly when every syndrome is zero, so a clean word ends here), syndromes from the remainder,
//! Berlekamp-Massey, Chien search over the n positions, Forney (error evaluator Omega = S * C mod x^R), then a re-check of the corrected word.
//! The corrections are written into the word as they are found, so a failed decode can leave a partly corrected word; the DAB variant (`keep_input`)
//! works on a copy instead, like the C++ it replaces.
//!
//! The J.83 Annex B code (128,122) over GF(128) shares the division and its tables; see `j83b_syndromes`.
use crate::gf::{Gf, GF};

/// Largest codeword (n = 255) and largest number of parity bytes handled by the fixed work buffers.
const MAX_N: usize = 255;

/// One Reed-Solomon code with `R` parity bytes, divided in `W` = ceil(R / 8) words. The divisor is g(x) * x^(8 W - R), whose degree fills the words;
/// g(x) = x^R + g_(R-1) x^(R-1) + ... + g_0. A remainder holds the coefficient of its highest power in the lowest byte of word 0.
/// `slice[k][v]` = v * x^(8 W + 7 - k) modulo the divisor.
pub struct RsCode<const R: usize, const W: usize> {
    slice: [[[u64; W]; 256]; 8],
}

impl<const R: usize, const W: usize> RsCode<R, W> {
    /// Builds the generator g(x) = prod_{i<R} (x + alpha^i) and the division tables at compile time.
    pub const fn new() -> RsCode<R, W> {
        RsCode::with_field(&Gf::new(), 0)
    }

    /// As `new`, over the field `f` with the roots alpha^fcr .. alpha^(fcr + R - 1). `encode` and `decode` are for GF(256) with fcr = 0 only.
    const fn with_field(f: &Gf, fcr: usize) -> RsCode<R, W> {
        // p[0..=R]: low power first, monic
        let mut p = [0u8; 33];
        p[0] = 1;
        let mut i = 0;
        while i < R {
            // multiply by (x + alpha^(fcr + i)): new[j + 1] ^= p[j], new[j] ^= p[j] * alpha^i
            let mut n = [0u8; 33];
            let mut j = 0;
            while j <= i {
                n[j + 1] ^= p[j];
                n[j] ^= f.mul(p[j], f.exp[fcr + i]);
                j += 1;
            }
            p = n;
            i += 1;
        }
        let mut slice = [[[0u64; W]; 256]; 8];
        let mut v = 0;
        while v < 256 {
            let mut j = 0;
            while j < R {
                slice[7][v][j / 8] |= (f.mul(v as u8, p[R - 1 - j]) as u64) << (8 * (j % 8));
                j += 1;
            }
            v += 1;
        }
        // one power higher each: shift by a byte, the byte that leaves goes through the last table
        let mut k = 7;
        while k > 0 {
            k -= 1;
            let mut v = 0;
            while v < 256 {
                let a = slice[k + 1][v];
                let top = (a[0] & 0xFF) as usize;
                let mut w = 0;
                while w < W {
                    let up = if w + 1 < W { a[w + 1] << 56 } else { 0 };
                    slice[k][v][w] = (a[w] >> 8 | up) ^ slice[7][top][w];
                    w += 1;
                }
                v += 1;
            }
        }
        RsCode { slice }
    }

    /// Eight more bytes of the word: r = (r * x^64 + d * x^(8 W)) modulo the divisor.
    #[inline(always)]
    fn step(&self, r: &mut [u64; W], d: u64) {
        let x = r[0] ^ d;
        let mut next = [0u64; W];
        next[..W - 1].copy_from_slice(&r[1..]);
        for (k, table) in self.slice.iter().enumerate() {
            let row = &table[(x >> (8 * k)) as u8 as usize];
            for (a, b) in next.iter_mut().zip(row.iter()) {
                *a ^= *b;
            }
        }
        *r = next;
    }

    /// (w(x) * x^R mod g(x)) * x^(8 W - R) for the word `w` (first byte = highest power): R bytes, then zeros. All zero exactly when g divides w.
    fn remainder(&self, w: &[u8]) -> [u64; W] {
        let mut r = [0u64; W];
        // the odd bytes come first, as the low end of a block with zeros in front
        let (head, body) = w.split_at(w.len() % 8);
        if !head.is_empty() {
            let mut d = [0u8; 8];
            d[8 - head.len()..].copy_from_slice(head);
            self.step(&mut r, u64::from_le_bytes(d));
        }
        for c in body.chunks_exact(8) {
            let mut d = [0u8; 8];
            d.copy_from_slice(c);
            self.step(&mut r, u64::from_le_bytes(d));
        }
        r
    }

    /// Systematic encoder: `out` (n = k + R bytes) gets `data` (k bytes) followed by the R parity bytes. Returns false when the lengths do not fit
    /// (`out.len() != data.len() + R`, or more than 255 bytes).
    pub fn encode(&self, data: &[u8], out: &mut [u8]) -> bool {
        if out.len() != data.len() + R || out.len() > MAX_N {
            return false;
        }
        let rem = self.remainder(data);
        out[..data.len()].copy_from_slice(data);
        for (j, p) in out[data.len()..].iter_mut().enumerate() {
            *p = (rem[j / 8] >> (8 * (j % 8))) as u8;
        }
        true
    }

    /// True when the word has a non-zero remainder; `s` receives the syndromes S_i = w(alpha^i).
    fn syndromes(&self, w: &[u8], s: &mut [u8; R]) -> bool {
        let rem = self.remainder(w);
        if rem.iter().all(|&x| x == 0) {
            *s = [0; R];
            return false;
        }
        for (i, si) in s.iter_mut().enumerate() {
            let mut a = 0u8;
            for j in 0..R {
                a = GF.mul(a, GF.exp[i]) ^ (rem[j / 8] >> (8 * (j % 8))) as u8;
            }
            // the remainder is that of w * x^R: take alpha^(i R) out again
            *si = GF.mul(a, GF.exp[(255 - i * R % 255) % 255]);
        }
        true
    }

    /// Decodes `r` (the full word, n bytes) in place. Returns the number of corrected bytes (0 for a clean word), -1 when the word is uncorrectable
    /// (more than R/2 errors or a failed re-check), -2 when `r.len()` is outside R+1..=255. With `keep_input` the word is only changed on success.
    pub fn decode(&self, r: &mut [u8], keep_input: bool) -> i32 {
        let n = r.len();
        if n <= R || n > MAX_N {
            return -2;
        }
        if keep_input {
            if self.remainder(r).iter().all(|&x| x == 0) {
                return 0;
            }
            let mut copy = [0u8; MAX_N];
            copy[..n].copy_from_slice(r);
            let v = self.decode_inplace(&mut copy[..n]);
            if v >= 0 {
                r.copy_from_slice(&copy[..n]);
            }
            v
        } else {
            self.decode_inplace(r)
        }
    }

    fn decode_inplace(&self, r: &mut [u8]) -> i32 {
        let n = r.len();
        let mut s = [0u8; R];
        if !self.syndromes(r, &mut s) {
            return 0;
        }
        // Berlekamp-Massey
        let mut c = [0u8; 33];
        let mut bb = [0u8; 33];
        c[0] = 1;
        bb[0] = 1;
        let mut l = 0usize;
        let mut m = 1usize;
        let mut b = 1u8;
        for i in 0..R {
            let mut d = s[i];
            for j in 1..=l {
                d ^= GF.mul(c[j], s[i - j]);
            }
            if d == 0 {
                m += 1;
                continue;
            }
            let t = c;
            let coef = GF.mul(d, GF.inv(b));
            for j in 0..=R {
                if j + m > R {
                    break;
                }
                c[j + m] ^= GF.mul(coef, bb[j]);
            }
            if 2 * l <= i {
                l = i + 1 - l;
                bb = t;
                b = d;
                m = 1;
            } else {
                m += 1;
            }
        }
        if l > R / 2 {
            return -1;
        }
        // Chien search: an error at power p (byte n-1-p) when C(alpha^-p) = 0
        let mut pos = [0usize; 16];
        let mut cnt = 0usize;
        for p in 0..n {
            let x = GF.exp[(255 - p) % 255];
            let mut v = 0u8;
            for i in (0..=l).rev() {
                v = GF.mul(v, x) ^ c[i];
            }
            if v == 0 {
                if cnt >= R / 2 {
                    return -1;
                }
                pos[cnt] = p;
                cnt += 1;
            }
        }
        if cnt != l {
            return -1;
        }
        // error evaluator Omega = S * C mod x^R
        let mut om = [0u8; 32];
        for i in 0..R {
            let mut a = 0u8;
            for j in 0..=i.min(l) {
                a ^= GF.mul(c[j], s[i - j]);
            }
            om[i] = a;
        }
        for &p in pos.iter().take(cnt) {
            let xp = GF.exp[p % 255];
            let xi = GF.exp[(255 - p) % 255];
            let mut num = 0u8;
            for i in (0..R).rev() {
                num = GF.mul(num, xi) ^ om[i];
            }
            // C'(x) keeps the odd terms: sum of C[i] x^(i-1) for odd i
            let mut den = 0u8;
            let mut i = 1;
            while i <= l {
                den ^= GF.mul(c[i], GF.exp[((255 - p) * (i - 1)) % 255]);
                i += 2;
            }
            if den == 0 {
                return -1;
            }
            r[n - 1 - p] ^= GF.mul(GF.mul(num, xp), GF.inv(den));
        }
        let mut s2 = [0u8; R];
        if self.syndromes(r, &mut s2) {
            return -1;
        }
        cnt as i32
    }
}

impl<const R: usize, const W: usize> Default for RsCode<R, W> {
    fn default() -> RsCode<R, W> {
        RsCode::new()
    }
}

/// DVB-T RS(204,188), t = 8 (EN 300 744 section 4.4: shortened from RS(255,239), field polynomial 0x11D, g = prod_{i=0}^{15} (x + alpha^i)).
pub static DVBT: RsCode<16, 2> = RsCode::new();
/// ATSC RS(207,187), t = 10 (A/53 part 2 section 6.4.1).
pub static ATSC: RsCode<20, 3> = RsCode::new();
/// DAB RS(120,110), t = 5 (EN 300 401 section 5.3.3, shortened from RS(255,245)).
pub static DAB: RsCode<10, 2> = RsCode::new();

// ---- ITU-T J.83 Annex B RS(128,122) over GF(128), field polynomial x^7 + x^3 + 1: 127 symbols with the roots alpha^1 .. alpha^5, then the extended
// symbol c(alpha^6). The divisor takes alpha^6 in as well, so one remainder carries all six syndromes.

const GF128: Gf = Gf::with_poly(0x89, 127);
static F128: Gf = GF128;
static J83B: RsCode<6, 1> = RsCode::with_field(&GF128, 1);

/// The remainder of a word without errors, for each value of its extended symbol: k * g(x), g the code's own generator (roots alpha^1 .. alpha^5),
/// with k = e * alpha^36 / g(alpha^6).
const fn j83b_clean() -> [u64; 128] {
    let f = GF128;
    let mut g = [0u8; 6];
    g[0] = 1;
    let mut i = 1;
    while i <= 5 {
        let mut j = i;
        while j > 0 {
            g[j] = g[j - 1] ^ f.mul(g[j], f.exp[i]);
            j -= 1;
        }
        g[0] = f.mul(g[0], f.exp[i]);
        i += 1;
    }
    let mut at6 = 0u8;
    let mut j = 6;
    while j > 0 {
        j -= 1;
        at6 = f.mul(at6, f.exp[6]) ^ g[j];
    }
    let scale = f.mul(f.exp[36], f.inv(at6));
    let mut out = [0u64; 128];
    let mut e = 0;
    while e < 128 {
        let k = f.mul(e as u8, scale);
        let mut j = 0;
        while j < 6 {
            out[e] |= (f.mul(k, g[5 - j]) as u64) << (8 * j);
            j += 1;
        }
        e += 1;
    }
    out
}

static J83B_CLEAN: [u64; 128] = j83b_clean();

/// Syndromes of a J.83 Annex B word of 128 seven-bit symbols: s[i] = c(alpha^(i+1)) over the first 127, the sixth with the extended symbol taken off.
/// Returns false (s all zero) for a word without errors, which costs the division only.
pub fn j83b_syndromes(w: &[u8; 128], s: &mut [u8; 6]) -> bool {
    let rem = J83B.remainder(&w[..127])[0];
    let ext = w[127];
    if J83B_CLEAN.get(ext as usize) == Some(&rem) {
        *s = [0; 6];
        return false;
    }
    for (i, si) in s.iter_mut().enumerate() {
        let root = F128.exp[i + 1];
        let mut a = 0u8;
        for j in 0..6 {
            a = F128.mul(a, root) ^ (rem >> (8 * j)) as u8;
        }
        // the remainder is that of c * x^6: take alpha^(6 (i + 1)) out again
        *si = F128.mul(a, F128.exp[127 - (i + 1) * 6]);
    }
    s[5] ^= ext;
    true
}
