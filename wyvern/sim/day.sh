cd /mnt/c/Users/overl/AppData/Local/Temp/claude/s/798566148921/scratchpad/sim; . ./models.sh; mkdir -p trd; rm -f g/d.*
for f in tr/20261225_* tr/2026122[67]_*; do { echo "90 0"; tail -n +2 $f; } > trd/$(basename $f); done
k=0; for m in "$M1" "$M2" "$M4" "$M3"; do k=$((k+1)); S="/root/simlink -g gs.toml -seeds 6 $m"
( echo "day m$k now $($S -d air2.toml trd/*)" > g/d.$k.0 ) & ( echo "day m$k hier $($S -d air2.toml -real -reprice -popage 120 trd/*)" > g/d.$k.1 ) & ( echo "day m$k new $($S -d air3.toml -real -reprice -popage 60 trd/*)" > g/d.$k.2 ) &
( echo "night m$k new $($S -d air3.toml -real -reprice -popage 60 tr/20261225_* tr/2026122[67]_*)" > g/d.$k.3 ) & done; wait; cat g/d.*
