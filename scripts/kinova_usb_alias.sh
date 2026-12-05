#!/usr/bin/env bash
# Give a micro-USB-connected Kinova Gen3 a second, laptop-side address.
#
# Every Gen3 is fixed at 192.168.1.10 on its micro-USB (RNDIS) link and the arm
# refuses to change it. This script finds the USB link the given arm is on and
# NATs ALIAS_IP -> 192.168.1.10 out of that link only, so:
#     192.168.1.11  -> this arm (alias)
#     192.168.1.10  -> the other arm (default, untouched)
#
# Usage:  sudo scripts/kinova_usb_alias.sh up   [ARM_MAC] [ALIAS_IP]
#         sudo scripts/kinova_usb_alias.sh down [ARM_MAC] [ALIAS_IP]
# Re-run "up" after replugging the arm (the USB interface name/address changes).
set -euo pipefail

ACTION=${1:-up}
ARM_MAC=${2:-b4:f8:1e:11:2a:33}   # second arm (serial WO558798-0 is the other one)
ALIAS=${3:-192.168.1.11}
ARM_IP=192.168.1.10
N=${ALIAS##*.}                    # 11
MARK=$((0x4b00 + N))
TABLE=$((4200 + N))
NFT_TABLE=kinova_alias_$N

teardown() {
  nft delete table ip "$NFT_TABLE" 2>/dev/null || true
  while ip rule del fwmark "$MARK" table "$TABLE" 2>/dev/null; do :; done
  ip route flush table "$TABLE" 2>/dev/null || true
  ip route del "$ALIAS/32" 2>/dev/null || true
}

if [[ $ACTION == down ]]; then teardown; echo "Alias $ALIAS removed."; exit 0; fi

# Find the RNDIS interface whose far end is ARM_MAC.
IF=""
for d in /sys/class/net/*; do
  i=${d##*/}
  [[ $(readlink -f "$d/device/driver" 2>/dev/null) == */rndis_host ]] || continue
  ping -c1 -W1 -I "$i" "$ARM_IP" >/dev/null 2>&1 || true
  mac=$(ip neigh show "$ARM_IP" dev "$i" | awk '/lladdr/{print $3}')
  if [[ ${mac,,} == "${ARM_MAC,,}" ]]; then IF=$i; break; fi
done
[[ -n $IF ]] || { echo "Arm $ARM_MAC not found on any USB link." >&2; exit 1; }

IFADDR=$(ip -4 -o addr show dev "$IF" | awk '{print $4}' | cut -d/ -f1 | head -1)
[[ -n $IFADDR ]] || { echo "$IF has no IPv4 address yet." >&2; exit 1; }
echo "Arm $ARM_MAC is on $IF (laptop side $IFADDR) -> alias $ALIAS"

teardown

# Prefer the other arm's link for plain 192.168.1.10 traffic.
nmcli device modify "$IF" ipv4.route-metric 2000 >/dev/null 2>&1 || true
sysctl -qw "net.ipv4.conf.$IF.rp_filter=0"

# Initial route lookup for the alias, then marked traffic is pinned to $IF.
ip route add "$ALIAS/32" dev "$IF" src "$IFADDR"
ip route add "$ARM_IP/32" dev "$IF" src "$IFADDR" table "$TABLE"
ip rule add fwmark "$MARK" table "$TABLE" priority 1000

nft -f - <<EOF
table ip $NFT_TABLE {
  chain mark_out {
    type route hook output priority mangle; policy accept;
    ip daddr $ALIAS meta mark set $MARK
  }
  chain dnat_out {
    type nat hook output priority -100; policy accept;
    ip daddr $ALIAS dnat to $ARM_IP
  }
  chain snat_post {
    type nat hook postrouting priority 100; policy accept;
    meta mark $MARK oifname "$IF" snat to $IFADDR
  }
}
EOF

if ping -c2 -W1 "$ALIAS" >/dev/null 2>&1; then
  echo "OK: arm reachable at $ALIAS"
else
  echo "WARNING: $ALIAS not answering ping" >&2; exit 1
fi
