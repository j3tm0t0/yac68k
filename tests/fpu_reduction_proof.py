#!/usr/bin/env python3
"""Proof that the reduction of angles in src/fpu_functions.cpp keeps its accuracy. Exact integers, no input, no options.

reduce() needs x * 2 / pi modulo 4, where x = m * 2^e with a 64-bit integer m. If x is close to a multiple of pi / 2,
the first bits of the fraction are all 0 or all 1 and lost. A continued fraction for every e gives the smallest distance
of x * 2 / pi from an integer over all m. The program also checks the table kTwoOverPi with its own value of pi.
"""
import math
import pathlib
import re
import sys

BITS = 17200        # of pi, after the binary point
WINDOW = 400        # of x * 2 / pi, after the binary point
CLAIM = -77         # logarithm of the distance that the code relies on
LAST = 16383 - 63   # largest e
WORDS = (LAST - 2) // 32 + 10


def arccot(n):
    term = (1 << BITS) // n
    total, k, sign = term, 1, -1
    while term:
        term //= n * n
        k += 2
        total += sign * (term // k)
        sign = -sign
    return total


def closest(t, limit):
    """(distance of m * t from an integer, m), both for the best 0 < m < limit; t and the distance times 2^WINDOW"""
    one = 1 << WINDOW
    r0, r1, m0, m1 = one, t % one, 0, 1
    best = min(r1, one - r1), 1
    while r1:
        q = r0 // r1
        r0, r1, m0, m1 = r1, r0 - q * r1, m1, m0 + q * m1
        if m1 >= limit:
            break
        best = min(best, (r1, m1))
    return best


def main():
    pi = 4 * (4 * arccot(5) - arccot(239))
    two_over_pi = (1 << 2 * BITS + 1) // pi
    source = (pathlib.Path(__file__).parent / "../src/fpu_tables.inc").read_text()
    table = re.search(r"kTwoOverPi\[\d+\] = \{(.*?)\}", source, re.S)[1]
    words = [int(w, 16) for w in re.findall(r"0x[0-9a-f]+", table)]
    ok = words == [two_over_pi >> BITS - 32 * (i + 1) & 0xffffffff for i in range(WORDS)]
    print(f"{len(words)} words of 2 / pi: {'OK' if ok else 'WRONG'}")

    # Below 1/2, that is, e < -64, nothing is reduced
    best = min((*closest(two_over_pi >> BITS - e - WINDOW, 1 << 64), e) for e in range(-64, LAST + 1))
    distance = math.log2(best[0]) - WINDOW
    print(f"closest to a multiple of pi / 2: 2^{distance:.2f} quarter turns, {best[1]:#x} * 2^{best[2]}")
    # The code cuts the table off after at least e + 286 bits, so the product is wrong by less than 2^(64 - 286)
    error = 64 - 286 - math.floor(distance)
    print(f"relative error of the fraction below 2^{error}")
    ok = ok and distance > CLAIM and error <= -128
    print("OK" if ok else "NOT PROVED")
    return 0 if ok else 1


sys.exit(main())
