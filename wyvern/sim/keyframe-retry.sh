cd /mnt/c/Users/overl/AppData/Local/Temp/claude/s/798566148921/scratchpad/sim; . ./models.sh; bash b.sh; rm -f g/i.*
r(){ n=$1; g=$2; shift 2; k=0; for m in "$M1" "$M2" "$M4" "$M3"; do k=$((k+1)); for D in tr trd; do echo "$k|$D.$n|$g|$m|$*|$D"; done; done; }
{ r 0ref gs.toml; r r200 gs.toml -retry 200; r r150 gs.toml -retry 150; r r100 gs.toml -retry 100; r i50 gs.toml -idrmin 50; r i50r150 gs.toml -idrmin 50 -retry 150; r i50r100 gs.toml -idrmin 50 -retry 100; r ovb1 gs_ovb1.toml; r i50r150ovb1 gs_ovb1.toml -idrmin 50 -retry 150; r r150ovb1 gs_ovb1.toml -retry 150; } > jobs
xargs -P 12 -d '\n' -I{} bash -c 'IFS="|" read k n g m o D <<< "$1"; echo "$n m$k $(/root/simlink -g $g -d air3.toml -real -reprice -popage 60 -seeds 10 $m $o $D/20261225_* $D/2026122[67]_*)" > g/i.$n.$k' _ {} < jobs
cat g/i.* | sed 's/ | downs.*12%:/ 12%:/; s/ 48%.*//; s/q max [0-9]* | //'
