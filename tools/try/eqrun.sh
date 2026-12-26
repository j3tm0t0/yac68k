S=/private/tmp/claude-501/s/360808824507/scratchpad; cd ~/.worktrees/yac68k-blocks060
cmake --build b-blk -j8 --target yac68k_bench 2>&1 | grep -E 'error' | head
D="-DYAC68K_WITH_68010 -DYAC68K_WITH_68020 -DYAC68K_WITH_68030 -DYAC68K_WITH_68040 -DYAC68K_WITH_68060"
c++ -std=c++11 -O2 -Iinclude -Itests/bench $S/eq.cpp b-blk/libyac68k*.a $D -o $S/eq-blk
for m in 68060cms 68060cs 68060cm 68060c 68060m; do for l in 0 1; do for n in 1 -20 -300 2560; do a="$m $l $n 0.5"; x=$($S/eq-ref ${=a}); y=$($S/eq-blk ${=a}); [ "$x" = "$y" ] && echo "ok $a" || echo "DIFF $a"; done; done; done | sort | uniq -c | awk '{print $2}' | sort | uniq -c
