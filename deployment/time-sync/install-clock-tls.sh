#!/usr/bin/env bash
set -euo pipefail

tls_dir=/etc/s100/clock-tls
if [[ -s "$tls_dir/cert.pem" && -s "$tls_dir/key.pem" ]]; then
    exit 0
fi
install -d -o root -g wheeltec -m 0750 "$tls_dir"
work=$(mktemp -d "$tls_dir/.generate.XXXXXX")
trap 'rm -f "$work/cert.pem" "$work/key.pem"; rmdir "$work"' EXIT

names="DNS:localhost,IP:127.0.0.1,IP:192.168.100.1"
board_name=$(hostname)
if [[ $board_name =~ ^[A-Za-z0-9][A-Za-z0-9.-]*$ ]]; then
    names+=",DNS:$board_name,DNS:$board_name.local"
fi
while read -r ip; do
    [[ -n $ip ]] && names+=",IP:$ip"
done < <(ip -4 -o addr show scope global | awk '{split($4,a,"/"); print a[1]}')

openssl req -x509 -newkey rsa:2048 -sha256 -nodes -days 1825 \
    -subj '/CN=S100 board clock' -addext "subjectAltName=$names" \
    -addext 'basicConstraints=critical,CA:FALSE' -addext 'extendedKeyUsage=serverAuth' \
    -keyout "$work/key.pem" -out "$work/cert.pem" 2>/dev/null
install -o root -g wheeltec -m 0640 "$work/key.pem" "$tls_dir/key.pem"
install -o root -g root -m 0644 "$work/cert.pem" "$tls_dir/cert.pem"
openssl x509 -in "$tls_dir/cert.pem" -noout -fingerprint -sha256
