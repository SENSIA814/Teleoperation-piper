#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
umask 077
host=$(.venv/bin/python -c 'import sys,ipaddress;print(ipaddress.IPv4Address(sys.argv[1]))' "${1:?用法 ./cert.sh 电脑局域网IPv4}")
mkdir -p .tls
tmp=$(mktemp -d .tls/new.XXXXXXXX)
openssl req -x509 -newkey rsa:2048 -sha256 -days 365 -nodes \
  -keyout "$tmp/key.pem" -out "$tmp/cert.pem" -subj '/CN=piper-pico' \
  -addext "subjectAltName=IP:$host,IP:127.0.0.1,DNS:localhost"
openssl verify -CAfile "$tmp/cert.pem" -verify_ip "$host" "$tmp/cert.pem"
for f in key.pem cert.pem; do
  if [[ -f ".tls/$f" ]]; then mv ".tls/$f" "$tmp/old-$f"; fi
  mv "$tmp/$f" ".tls/$f"
done
rmdir "$tmp" 2>/dev/null || echo "旧证书已备份至 $tmp"
openssl x509 -in .tls/cert.pem -noout -fingerprint -sha256
