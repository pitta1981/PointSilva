//! Deterministic sampling, bit-compatible with the C++ builder on libc++.
//!
//! The C++ octree builder draws its internal-node samples with
//! `std::mt19937_64`, `std::uniform_int_distribution<int64_t>` and
//! `std::shuffle`. The engine is fully specified by the standard; the
//! distribution and the shuffle are not, so they are reproduced here exactly
//! as libc++ (the standard library on macOS) implements them. With the same
//! seeds the Rust importer therefore picks the same sample points, and an
//! .ooc it writes describes the same tree as one written by the C++ code —
//! which is what makes the two implementations directly comparable.

pub struct Mt19937_64 {
    mt: [u64; 312],
    idx: usize,
}

impl Mt19937_64 {
    const N: usize = 312;
    const M: usize = 156;
    const MATRIX_A: u64 = 0xB502_6F5A_A966_19E9;
    const UPPER: u64 = 0xFFFF_FFFF_8000_0000;
    const LOWER: u64 = 0x7FFF_FFFF;

    pub fn new(seed: u64) -> Self {
        let mut mt = [0u64; 312];
        mt[0] = seed;
        for i in 1..Self::N {
            mt[i] = 6_364_136_223_846_793_005u64
                .wrapping_mul(mt[i - 1] ^ (mt[i - 1] >> 62))
                .wrapping_add(i as u64);
        }
        Mt19937_64 { mt, idx: Self::N }
    }

    fn twist(&mut self) {
        for i in 0..Self::N {
            let x = (self.mt[i] & Self::UPPER) | (self.mt[(i + 1) % Self::N] & Self::LOWER);
            let mut xa = x >> 1;
            if x & 1 != 0 {
                xa ^= Self::MATRIX_A;
            }
            self.mt[i] = self.mt[(i + Self::M) % Self::N] ^ xa;
        }
        self.idx = 0;
    }

    pub fn next_u64(&mut self) -> u64 {
        if self.idx >= Self::N {
            self.twist();
        }
        let mut x = self.mt[self.idx];
        self.idx += 1;
        x ^= (x >> 29) & 0x5555_5555_5555_5555;
        x ^= (x << 17) & 0x71D6_7FFF_EDA6_0000;
        x ^= (x << 37) & 0xFFF7_EEE0_0000_0000;
        x ^= x >> 43;
        x
    }
}

/// `std::uniform_int_distribution<int64_t>(a, b)(rng)` as libc++ computes it:
/// the smallest number of engine bits covering the range, rejection-sampled.
pub fn uniform_int(rng: &mut Mt19937_64, a: i64, b: i64) -> i64 {
    let rp: u64 = (b as u64).wrapping_sub(a as u64).wrapping_add(1);
    if rp == 1 {
        return a;
    }
    if rp == 0 {
        // Full 64-bit range: one engine draw, unmasked.
        return rng.next_u64() as i64;
    }
    let mut w = 64 - rp.leading_zeros() as u64 - 1;
    if rp & (u64::MAX >> (64 - w)) != 0 {
        w += 1;
    }
    let mask = if w >= 64 { u64::MAX } else { u64::MAX >> (64 - w) };
    loop {
        let u = rng.next_u64() & mask;
        if u < rp {
            return (u as i64).wrapping_add(a);
        }
    }
}

/// `std::shuffle(v.begin(), v.end(), rng)` as libc++ implements it.
pub fn shuffle<T>(v: &mut [T], rng: &mut Mt19937_64) {
    let n = v.len();
    if n <= 1 {
        return;
    }
    let mut d = (n - 1) as i64;
    let last = n - 1;
    let mut first = 0usize;
    while first < last {
        let i = uniform_int(rng, 0, d);
        if i != 0 {
            v.swap(first, first + i as usize);
        }
        first += 1;
        d -= 1;
    }
}

fn mix_bits64(mut x: u64) -> u64 {
    x = (x ^ (x >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    x ^ (x >> 31)
}

/// Seed derived from a node's spatial identity (box + level + salt), never
/// from its slot index — same as `nodeSampleRng` in OocCloud.cpp.
pub fn node_sample_rng(bmin: &[f32; 3], bmax: &[f32; 3], level: i32, salt: u32) -> Mt19937_64 {
    let words: [u32; 8] = [
        bmin[0].to_bits(),
        bmin[1].to_bits(),
        bmin[2].to_bits(),
        bmax[0].to_bits(),
        bmax[1].to_bits(),
        bmax[2].to_bits(),
        level as u32,
        salt,
    ];
    let mut seed: u64 = 0x9E37_79B9_7F4A_7C15;
    for w in words {
        seed = mix_bits64(seed ^ w as u64);
    }
    Mt19937_64::new(seed)
}

pub const SALT_OCTANT_QUOTA: u32 = 1;

/// `k` distinct indices drawn uniformly from [0, n), ascending
/// (drawSortedSample in OocCloud.cpp).
pub fn draw_sorted_sample(k: i64, n: i64, rng: &mut Mt19937_64, out: &mut Vec<i64>) {
    out.clear();
    if k <= 0 || n <= 0 {
        return;
    }
    if k >= n {
        out.extend(0..n);
        return;
    }
    let complement = k > n / 2;
    let m = if complement { n - k } else { k };

    let mut pick: Vec<i64> = Vec::with_capacity(m as usize);
    while (pick.len() as i64) < m {
        let missing = m - pick.len() as i64;
        for _ in 0..missing {
            pick.push(uniform_int(rng, 0, n - 1));
        }
        pick.sort_unstable();
        pick.dedup();
    }
    if !complement {
        *out = pick;
        return;
    }
    out.reserve(k as usize);
    let mut j = 0usize;
    for i in 0..n {
        if j < pick.len() && pick[j] == i {
            j += 1;
            continue;
        }
        out.push(i);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mt19937_64_reference_value() {
        // C++ [rand.predef]: the 10000th invocation of a default-constructed
        // mt19937_64 (seed 5489) produces 9981545732273789042.
        let mut r = Mt19937_64::new(5489);
        let mut v = 0;
        for _ in 0..10000 {
            v = r.next_u64();
        }
        assert_eq!(v, 9_981_545_732_273_789_042);
    }

    #[test]
    fn sample_is_sorted_distinct_and_in_range() {
        let mut rng = Mt19937_64::new(42);
        let mut out = Vec::new();
        for &(k, n) in &[(10i64, 100i64), (90, 100), (1, 1), (5, 5), (8000, 50001)] {
            draw_sorted_sample(k, n, &mut rng, &mut out);
            assert_eq!(out.len() as i64, k);
            assert!(out.windows(2).all(|w| w[0] < w[1]));
            assert!(out.iter().all(|&v| v >= 0 && v < n));
        }
    }
}
