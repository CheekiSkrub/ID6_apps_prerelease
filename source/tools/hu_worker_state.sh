# Read-only snapshot of the deck workers on the head unit (QNX): which workers run, which
# local ports and libraries they hold, and the DCT / gateway settings files.
# It changes nothing and sends nothing to any ECU. Run it from a computer on the car's network:
#   curl -fsSL <raw url of this file> | ssh root@169.254.199.119 'sh -s' | tee hu-worker-blank.txt
ID5=/var/opt/hmi/data/ID5
echo "== time"; date
echo "== system"; pidin info 2>&1
echo "== settings"
ls -la $ID5/ID6DctTemperature.prefs $ID5/gateway-ip.txt $ID5/Plugins/ID6LibraryLab/gateway-ip.txt 2>&1
echo "-- DCT prefs content:"; cat $ID5/ID6DctTemperature.prefs 2>&1; echo
echo "-- gateway-ip.txt content:"; cat $ID5/gateway-ip.txt $ID5/Plugins/ID6LibraryLab/gateway-ip.txt 2>&1; echo
echo "== processes with arguments"; pidin ar 2>&1
for w in warmdeck-collector-qnx boostdeck-collector-qnx; do
    echo "== $w start time"; pidin -P $w ti 2>&1
    echo "== $w threads"; pidin -P $w 2>&1
    echo "== $w libraries"; pidin -P $w mem 2>&1
    echo "== $w fds"; pidin -P $w fds 2>&1
done
echo "== sockets"; netstat -an 2>&1
echo "== end"
