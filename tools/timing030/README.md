# The MC68030's timing tables

MC68030 User's Manual, third edition (UM30), section 11, transcribed by hand from the page images (the PDF's text
layer drops rows and misreads values). One line per printed row; the column `note` says what was checked against the
image, and where a value looks misprinted. An independent transcription for the tests (`tests/m68030/timing_tables.h`)
was compared with this one mechanically and agrees in every row.

| File | What |
| --- | --- |
| `um30-tables.tsv` | 11.6.1 to 11.6.18 and 11.7 (11-26 to 11-60): head, tail, CC and NCC with their reads, prefetches and writes; `marks` as printed (11-60 prints them after the instruction) |
| `um30-walk.tsv` | 11-57: the table search times by descriptor formats, with all, the page and no U / M bits to write |
| `um30-formulas.tsv` | equations 11-1 and 11-2, the data cache rules (11.4), the wait state rules (11.5), the NCC with wait states (11-23) and MOVEM (11-39) |
| `um30-examples.tsv` | the examples of 11-9 to 11-23, with each printed total |
| `gen.py` | makes `src/m68030_timing_data.inc`: `python3 tools/timing030/gen.py > src/m68030_timing_data.inc` |

A row's mark names the effective address table to add by the legend of its own page; the same mark means another
table on another page (`LEGEND` in `gen.py`).

## Corrections

The TSV keeps the printed values. `gen.py` applies these, and stops if a printed value is not the one it expects:

| Page | Row | Printed | Used | Why |
| --- | --- | --- | --- | --- |
| 11-31 | cea ([B],I,d32) | 2 reads | 1 | every other memory indirect row of the calculate tables has 1 |
| 11-34 | ciea #<data>.L,([B],I,d16) | 2 reads | 1 | the same |
| 11-40 | ADD.W EA,An | ADD.W | ADDA.W EA,An | the other rows of the table, and SUBA.W EA,An (11-41), have ADDA / SUBA |
| 11-45 | ROXd Mem by 1 | no write | 1 write | it writes its operand back as the other shifts in memory do |
| 11-51 | RTE (Short Fault) | NCC 26 | 36 | below its CC of 36; the NCC as the CC (no share for its prefetches) |
| 11-58 | MMU ea ([d16,B],I,d32) | no row | as ([d16,B],d32) | the I / no I pairs of the table are equal |
| 11-38 | MOVE EA,([d16,An]) | no row | not used | memory indirection takes the B rows (README, "Time of the 68030") |

Rows printed as they are, though doubtful, and used so:

- 11-50 BKPT: CC 9 and NCC 9 without a prefetch.
- 11-57 xSLLx without U and M bits: 44, where the formula of 11-54 / 11-55 gives 42; the core uses the formula.
- 11-29 and 11-30 fiea #<data>.W,(d32,B) and #<data>.L,(d32,B): heads 10 and 12, where the other (d32,B) rows have 4
  to 6.
- 11-12 SUBA.L D1,A2 in the example of equation 11-1: head 4 and CC 4, where the table has 2 and 2 (SUBA.W has 4).

## The examples

`um30-examples.tsv` has the examples of 11.3 to 11.5 with their printed totals. The core gives those with the code in
the cache, 11-12 to 11-22 (the sequence run twice, the second time measured, 32-bit synchronous ports; in 11-22 the
operand of AND's memory indirection on a page that CIIN keeps out of the data cache, so that its read misses as the
example has it), but two. The examples of 11-9 and 11-10 (alignment, no cache) are not compared: their timelines place
each prefetch, where the core charges a share of NCC - CC for each long word of code fetched. The two:

- 11-12 (equation 11-1): 4 clocks where 6 are printed, by the SUBA.L row above.
- 11-22 (data cache and 2 wait states): 47 clocks where 45 are printed. TAS's write has its 2 wait states, as every
  other write of the examples (rule 3a, 11-19); the printed line "TAS Mem **" adds only those of its read.
