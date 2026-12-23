# Task: an emulator of the TB-1 board with yac68k

You are testing the documentation of yac68k, a C++ library that emulates the MC68000 CPU. Write an emulator of an
invented board with it, using only the documentation in this directory. What matters most is your report of what was
missing or unclear in the documentation. Whether the program works comes second.

## What you have

All of it is in the working directory (`<DIR>`):

- `README.md` and `docs/`: the library's documentation.
- `include/yac68k/m68k.h`: the library's header.
- `prefix/`: the library, built and installed with `cmake --install` (headers, static library, CMake package).
- `board.md`: the description of the board and of the program to write.
- `rom.bin` and `rom.lst`: the ROM and a listing of its program.

Use nothing else: no web, no other files on this machine, no source code of the library. The README links to files
that are not here (examples, sources, tests). Do not look for them; if you wanted one, write that in the report.

Build with CMake and `find_package(yac68k)`, with `-DCMAKE_PREFIX_PATH=<DIR>/prefix`, not with `FetchContent`. A C++
compiler and CMake are installed.

## What to deliver

In `<DIR>/work/`:

1. The source of the emulator and its `CMakeLists.txt`. The program is `board`, used as `board.md` says.
2. `report.md`, written while you work, not only at the end:
   - every point where you had to guess how the library behaves, and what you guessed;
   - every question you would have asked the authors;
   - every compile error, run-time error or wrong result that the documentation caused or did not prevent, with how you
     found the cause;
   - what you looked for in the documentation and did not find, and links you wanted to follow;
   - anything in the documentation that was wrong, or that contradicted something else in it.
   For each point, quote the place in the documentation (file and section) that you read.
3. At the end of `report.md`: the output of `board rom.bin` and of `board rom.bin --state-check 3000`.

Do not change `README.md`, `docs/` or the header. When you are done, stop; someone else evaluates the program.
