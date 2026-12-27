cd /mnt/c/Users/overl/AppData/Local/Temp/claude/s/798566148921/scratchpad/sim; . ./models.sh; k=0
for m in "$M1" "$M2" "$M4" "$M3"; do k=$((k+1))
 for g in "tr/20261225_*" "tr/2026122[67]_*"; do n=$(echo $g|cut -c10-13)
 ( echo "m$k $n before $(/root/simlink -g gs.toml -d air2.toml -seeds 20 $m $g)" > f.$k.$n.a ) & ( echo "m$k $n after  $(/root/simlink -g gs.toml -d air2.toml -seeds 20 $m -reprice -popage 120 $g)" > f.$k.$n.b ) & done; wait; done; cat f.*.a f.*.b | sort
