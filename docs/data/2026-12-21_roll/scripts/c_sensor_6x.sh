D=/tmp/claude-1000/s/949226423299/scratchpad; S=$D/pair_move_startlow.py
leg() { o=$(python3 $S "$@" 2>&1); echo "$o" | grep -v "t="; echo "$o" | grep -q "LAG\|STALL\|timeout\|signal\|refusing\|no reply\|b endstop\|Error" && { echo "ABORTING LOOP"; exit 1; }; }
for r in 1 2 3 4 5 6; do
  echo "=== round $r CW";  leg c ccw 20 b cw 20 --speed 10 --start-low c --csv $D/r${r}_cw.csv
  echo "=== round $r CCW"; leg c cw 22 b ccw 22 --speed 10 --csv $D/r${r}_ccw.csv
done
