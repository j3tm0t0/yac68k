# Third-party material

## SingleStepTests/m68000

Some expected values in `tests/cpu_divbcd_test.cpp` (operands, flags, results and cycle counts of register-direct
DIVU, DIVS, ABCD, SBCD and NBCD tests) are taken from SingleStepTests/m68000
(https://github.com/SingleStepTests/m68000, commit 64b253116a3de04aaac4346c43680960dc9b67e5, files `v1/*.json.bin`).
The test data itself is not in this repository: `tests/sst/fetch.sh` downloads it at that commit for the `sst` test
(docs/testing.md).

```
MIT License

Copyright (c) 2024 SingleStepTests

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

## M68060 Software Package (itest and ftest)

`tests/itest/fetch.sh` downloads two tests of Motorola's M68060 Software Package from NetBSD's source tree
(`sys/arch/m68k/060sp/dist/`, commit ec66300d5cdda1bd868c6964ade3fc0c5f3d567f):

- `itest.sa`, the integer test, SHA-256 c9619f5aa938d2406695fef8617a3ab45f9eeb693416b3175a50b2f28c268395, which
  `tests/itest/itest_runner.cpp` runs on the 68020
- `ftest.sa`, the FPU test, SHA-256 d9c5adfb87f78b86d98588e7388126f89c8113c2972140a4d3fb1d74884d0166, which
  `tests/itest/ftest_runner.cpp` runs on the 68020 and the 68030 with an MC68881 and an MC68882

The files are not in this repository and are not changed. The runners hold the lines that the tests print when every
group passes. That of `ftest` also holds the results that differ, with the reason, the first 8 bytes of the subroutine
that compares the registers, by which it finds it, and where the subroutine has them on the stack. Their notice allows
this:

```
M68060 Software Package Copyright (C) 1993, 1994, 1995, 1996 Motorola Inc.
All rights reserved.

THE SOFTWARE is provided on an "AS IS" basis and without warranty.
To the maximum extent permitted by applicable law,
MOTOROLA DISCLAIMS ALL WARRANTIES WHETHER EXPRESS OR IMPLIED,
INCLUDING IMPLIED WARRANTIES OF MERCHANTABILITY OR FITNESS
FOR A PARTICULAR PURPOSE and any warranty against infringement with
regard to the SOFTWARE (INCLUDING ANY MODIFIED VERSIONS THEREOF)
and any accompanying written materials.

To the maximum extent permitted by applicable law,
IN NO EVENT SHALL MOTOROLA BE LIABLE FOR ANY DAMAGES WHATSOEVER
(INCLUDING WITHOUT LIMITATION, DAMAGES FOR LOSS OF BUSINESS PROFITS,
BUSINESS INTERRUPTION, LOSS OF BUSINESS INFORMATION, OR OTHER PECUNIARY LOSS)
ARISING OF THE USE OR INABILITY TO USE THE SOFTWARE.

Motorola assumes no responsibility for the maintenance and support
of the SOFTWARE.

You are hereby granted a copyright license to use, modify, and distribute the
SOFTWARE so long as this entire notice is retained without alteration
in any modified and/or redistributed versions, and that such modified
versions are clearly identified as such.
No licenses are granted by implication, estoppel or otherwise under any
patents or trademarks of Motorola, Inc.
```
