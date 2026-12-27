cd /mnt/c/Users/overl/AppData/Local/Temp/claude/s/798566148921/scratchpad/sim; . ./models.sh; F=-100,-76,-71,-67,-62,-57
for c in 8 145; do for m in "$M1" "$M4"; do echo "## chip $c  $m"
echo " 27 bad 0211-12 $(/root/simlink -chip $c -g gs_b822e27.toml -d air.toml -seeds 8 $m -floors $F -ret 4 -ackw 25 tr/20261227_0211* tr/20261227_0212*)"
echo " 27 none 0215   $(/root/simlink -chip $c -g gs_b822e27.toml -d air.toml -seeds 8 $m -floors $F tr/20261227_0215*)"
echo " 26 21-22h      $(/root/simlink -chip $c -g gs.toml -d air.toml -seeds 4 $m tr/20261226_21* tr/20261226_22*)"; done; done
