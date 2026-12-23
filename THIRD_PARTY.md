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
