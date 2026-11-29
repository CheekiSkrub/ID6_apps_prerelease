# Records the deck workers' state on the head unit (QNX) every 10 seconds for 15 minutes, so the
# state can be read back after the laptop cable has been unplugged and plugged in again.
# It sends nothing to any ECU. Its only write is the log, in RAM: /dev/shmem/hu-worker-watch.txt
# (gone at the next head unit restart). Start it, unplug, reproduce, plug in again, then read it:
#   ssh root@169.254.199.119 'sh -s' < hu_worker_watch.sh
#   ssh root@169.254.199.119 'cat /dev/shmem/hu-worker-watch.txt' > hu-worker-watch.txt
OUT=/dev/shmem/hu-worker-watch.txt
(
    trap '' HUP
    i=0
    while [ $i -lt 90 ]; do
        echo "==== sample $i"; date
        for w in warmdeck-collector-qnx boostdeck-collector-qnx; do
            echo "== $w"; pidin -P $w ar 2>&1
            echo "== $w libraries"; pidin -P $w mem 2>&1
        done
        echo "== sockets"; netstat -an 2>&1
        sleep 10
        i=$((i+1))
    done
    echo "==== finished"; date
) > $OUT 2>&1 < /dev/null &
echo "Recording to $OUT for 15 minutes. You can unplug now."
