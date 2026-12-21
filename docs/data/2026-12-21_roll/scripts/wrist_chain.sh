cd /home/maggied/arctos_repo/ros2_package/arctos_can_control/arctos_can_control
D=/tmp/claude-1000/s/949226423299/scratchpad; S=$D/pair_move_startlow.py; V=30
leg() { name=$1; shift; echo "=== $name"; o=$(python3 "$@" 2>&1); echo "$o" | grep -v "^  t="; if echo "$o" | grep -q "LAG\|STALL\|timeout\|signal\|refusing\|no reply\|Error"; then echo "ABORTING CHAIN"; exit 1; fi; }
leg "roll to C sensor"   joint_pair_move.py c cw 160 b ccw 160 --speed $V --csv $D/f_roll.csv
leg "roll back 5"        $S c ccw 5 b cw 5 --speed $V --start-low c --csv $D/f_roll_back.csv
leg "tilt down to B Dir" joint_pair_move.py c cw 120 b cw 120 --speed $V --csv $D/f_down.csv
leg "down back 5"        $S c ccw 5 b ccw 5 --speed $V --start-low b --csv $D/f_down_back.csv
leg "tilt up to B En"    joint_pair_move.py c ccw 120 b ccw 120 --speed $V --csv $D/f_up.csv
leg "up back 5"          $S c cw 5 b cw 5 --speed $V --start-low b --csv $D/f_up_back.csv
echo "CHAIN DONE"
