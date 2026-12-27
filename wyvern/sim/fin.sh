cd /mnt/c/Users/overl/AppData/Local/Temp/claude/s/798566148921/scratchpad/sim; . ./models.sh; k=0; G="tr/20261225_* tr/2026122[67]_*"
for m in "$M1" "$M2" "$M4" "$M3"; do k=$((k+1)); S="/root/simlink -g gs.toml -d air2.toml -seeds 12 $m"
 ( echo "m$k 1now       $($S $G)" > f.$k.a ) & ( echo "m$k 2new       $($S -real -reprice -popage 120 $G)" > f.$k.b ) &
 ( echo "m$k 3new+rep   $($S -real -reprice -popage 120 -ret 4 -ackw 10 $G)" > f.$k.c ) & ( echo "m$k 4new+rep.5 $($S -real -reprice -popage 120 -ret 4 -ackw 10 -budget .5 $G)" > f.$k.d ) & wait; done; cat f.[1-4].[a-d] | sort
