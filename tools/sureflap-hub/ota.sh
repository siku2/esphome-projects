#!/bin/sh
# Wraps smp_serial.py (MCUboot serial recovery) and smpmgr (mcumgr firmware over UDP).
set -eu

here=$(dirname "$0")

usage() {
	cat <<'EOF'
usage: ota.sh serial PORT echo|list|reset
       ota.sh serial PORT upload IMAGE
       ota.sh udp IP list
       ota.sh udp IP upload IMAGE
       ota.sh udp IP test HASH
       ota.sh udp IP confirm
       ota.sh udp IP reset
       ota.sh udp IP upgrade IMAGE

serial: hold the button, reset the hub, then run the command.
udp: only for firmware that still has mcumgr. Newer firmware uses the ESPHome OTA.
     Needs smpmgr (nix develop .#zephyr-sureflap-hub). The app listens on port 1337.
upgrade: upload, mark for test and reset in one step.
EOF
	exit 2
}

[ $# -ge 3 ] || usage
mode=$1
target=$2
cmd=$3
shift 3

case "$mode" in
serial)
	case "$cmd" in
	echo) python3 "$here/smp_serial.py" "$target" echo "${1:-ping}" ;;
	list | reset) python3 "$here/smp_serial.py" "$target" "$cmd" ;;
	upload) python3 "$here/smp_serial.py" "$target" upload "$1" ;;
	*) usage ;;
	esac
	;;
udp)
	smp() { smpmgr --ip "$target" --timeout 10 --mtu 1024 "$@"; }
	case "$cmd" in
	list) smp image state-read ;;
	upload) smp image upload "$1" ;;
	test) smp image state-write "$1" ;;
	confirm) smp image state-write --confirm ;;
	reset) smp os reset ;;
	upgrade) smp upgrade "$1" ;;
	*) usage ;;
	esac
	;;
*) usage ;;
esac
