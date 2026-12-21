cd /home/maggied/arctos_repo/ros2_package/arctos_can_control/arctos_can_control
D=/tmp/claude-1000/s/949226423299/scratchpad; V=30
sw() { name=$1; shift; echo "=== $name"; o=$(python3 joint_endstop_sweep.py --id 0x05 --gear 67.82 --cwbyte 0x00 --speed $V --watch 0x06 "$@" 2>&1); echo "$o" | grep -v "^ *t=" | grep -v "deg io="; echo "$o" | grep -q "stall\|silent\|timeout\|refus\|moved\|Error" && { echo "ABORTING CHAIN"; exit 1; }; }
sw "down to B Dir"        --dir cw  --deg 240 --csv $D/fb_down.csv
sw "back until clear"     --dir ccw --deg 30 --backoff --csv $D/fb_down_clear.csv
sw "back 5 more"          --dir ccw --deg 5 --csv $D/fb_down_back5.csv
sw "up to B En"           --dir ccw --deg 240 --csv $D/fb_up.csv
sw "back until clear"     --dir cw  --deg 30 --backoff --csv $D/fb_up_clear.csv
sw "back 5 more"          --dir cw  --deg 5 --csv $D/fb_up_back5.csv
echo "CHAIN DONE"
