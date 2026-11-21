"""Cross-language check of the C++ random-number generator (src/core/random.hpp).

The Python code below is written from the published algorithm descriptions
(SplitMix64, xoshiro256** 1.0, 53-bit uniform conversion), not from the C++.
Matching bit-for-bit shows the C++ implements those algorithms as documented,
which is what makes seeded runs reproducible and auditable.
"""

import csv
import io
import subprocess

import pytest

from conftest import find_exe

MASK = (1 << 64) - 1


def splitmix64(state: int) -> tuple[int, int]:
    state = (state + 0x9E3779B97F4A7C15) & MASK
    z = state
    z = ((z ^ (z >> 30)) * 0xBF58476D1CE4E5B9) & MASK
    z = ((z ^ (z >> 27)) * 0x94D049BB133111EB) & MASK
    return state, z ^ (z >> 31)


def rotl(x: int, k: int) -> int:
    return ((x << k) | (x >> (64 - k))) & MASK


class Xoshiro256ss:
    def __init__(self, seed: int, stream: int):
        x = seed ^ ((stream * 0xD1342543DE82EF95) & MASK)
        self.s = []
        for _ in range(4):
            x, out = splitmix64(x)
            self.s.append(out)

    def next(self) -> int:
        s = self.s
        result = (rotl((s[1] * 5) & MASK, 7) * 9) & MASK
        t = (s[1] << 17) & MASK
        s[2] ^= s[0]
        s[3] ^= s[1]
        s[1] ^= s[2]
        s[0] ^= s[3]
        s[2] ^= t
        s[3] = rotl(s[3], 45)
        return result


@pytest.fixture(scope="module")
def rows():
    exe = find_exe("vtvl_core_crosscheck", "VTVL_CROSSCHECK_EXE")
    if exe is None:
        pytest.skip("vtvl_core_crosscheck not built; set VTVL_CROSSCHECK_EXE")
    out = subprocess.run([str(exe), "--rng"], check=True, capture_output=True, text=True).stdout
    return list(csv.DictReader(io.StringIO(out)))


def test_integer_outputs_match_bit_for_bit(rows):
    gens = {}
    for row in rows:
        key = (int(row["seed"]), int(row["stream"]))
        gens.setdefault(key, Xoshiro256ss(*key))
        assert int(row["u64"]) == gens[key].next(), row
    assert len(rows) == 40


def test_uniform_is_the_top_53_bits(rows):
    gens = {}
    for row in rows:
        key = (int(row["seed"]), int(row["stream"]))
        gens.setdefault(key, Xoshiro256ss(*key))
        assert float(row["uniform"]) == (gens[key].next() >> 11) * 2.0**-53, row
