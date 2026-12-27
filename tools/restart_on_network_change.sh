#!/bin/bash
# Restarts the tank's own services when its network addresses change. Run by rasptank-netwatch.service.
# ROS only uses the addresses a program had when it started. After a change, for example when the network
# cable is unplugged, old and newly started programs may not find each other.
addresses() { ip -o -4 addr show scope global | awk '{print $2, $4}' | sort; }

exec 3< <(exec ip -4 monitor address)
# The ultrasonic service waits just as long for a network at power-up.
for _ in {1..30}; do [ -n "$(addresses)" ] && break; sleep 1; done
sleep 1
old=$(addresses)
echo "watching: ${old//$'\n'/, }"

while read -r -u 3 _; do
  while read -r -u 3 -t 3 _; do :; done  # wait until it has been quiet for 3 s
  new=$(addresses)
  # Without any network the programs still reach each other, so wait for the next address.
  [ -z "$new" ] || [ "$new" = "$old" ] && continue
  echo "changed to: ${new//$'\n'/, }"
  old=$new
  systemctl try-restart rasptank-ultrasonic rasptank-display rasptank-leds
done
echo "ip monitor stopped"; exit 1
