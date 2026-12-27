cd /mnt/c/Users/overl/AppData/Local/Temp/claude/s/798566148921/scratchpad/sim; . ./models.sh; bash b.sh; rm -f g/b.*
for w in .5 .4 .35 .3; do sed "s/^\[encoder\]/[encoder]\nweak_airtime = 0$w/" air2.toml > air_w$w.toml; done
r(){ n=$1; d=$2; shift 2; k=0; for m in "$M1" "$M2" "$M4" "$M3"; do k=$((k+1)); echo "$k|$n|$d|$m|$*"; done; }
{ r 0now air2.toml; r 1hier air2.toml -real -reprice -popage 120; for w in .5 .4 .35 .3; do for a in 80 60 50; do r w$w-a$a air_w$w.toml -real -reprice -popage $a; done; done
 r w.4-a60-rep air_w.4.toml -real -reprice -popage 60 -ret 4 -ackw 10;  r w.3-a60-rep air_w.3.toml -real -reprice -popage 60 -ret 4 -ackw 10; r w.4-a60-rep2 air_w.4.toml -real -reprice -popage 60 -ret 2 -ackw 10; } > jobs
xargs -P 10 -d '\n' -I{} bash -c 'IFS="|" read k n d m o <<< "$1"; echo "m$k $n $(/root/simlink -g gs.toml -d $d -seeds 12 $m $o tr/20261225_* tr/2026122[67]_*)" > g/b.$k.$n' _ {} < jobs
cat g/b.* | sed 's/ | downs.*18%:/ 18%:/; s/ 42%.*//; s/q max [0-9]* | //'
