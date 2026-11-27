#!/usr/bin/env bash

V2RAY_PORT="${V2RAY_PORT:-30808}"

_v2ray_host() {
  if [[ -n "${V2RAY_HOST_OVERRIDE:-}" ]]; then
    printf '%s\n' "$V2RAY_HOST_OVERRIDE"
  elif timeout 1 bash -c "</dev/tcp/127.0.0.1/${V2RAY_PORT}" 2>/dev/null; then
    # In mirrored WSL, Windows and Linux can reach each other through localhost.
    printf '127.0.0.1\n'
  else
    # In NAT mode, reach the Windows host through WSL's default gateway.
    ip route show default | awk '/default/ {print $3; exit}'
  fi
}

proxy_on() {
  local host
  host="$(_v2ray_host)" || return 1
  [[ -n "$host" ]] || { echo "Could not determine Windows proxy address"; return 1; }
  local http_proxy_url="http://${host}:${V2RAY_PORT}"
  local socks_proxy_url="socks5h://${host}:${V2RAY_PORT}"
  export http_proxy="$http_proxy_url" https_proxy="$http_proxy_url"
  export HTTP_PROXY="$http_proxy_url" HTTPS_PROXY="$http_proxy_url"
  export all_proxy="$socks_proxy_url" ALL_PROXY="$socks_proxy_url"
  export no_proxy="localhost,127.0.0.1,::1,172.21.192.130,172.21.192.132"
  export NO_PROXY="$no_proxy"
  echo "WSL proxy enabled: ${host}:${V2RAY_PORT}"
}

proxy_off() {
  unset http_proxy https_proxy HTTP_PROXY HTTPS_PROXY all_proxy ALL_PROXY no_proxy NO_PROXY
  echo "WSL proxy disabled"
}

proxy_test() {
  local host
  host="$(_v2ray_host)"
  if ! timeout 3 bash -c "</dev/tcp/${host}/${V2RAY_PORT}" 2>/dev/null; then
    echo "Cannot reach v2rayN at ${host}:${V2RAY_PORT}"
    return 1
  fi
  echo -n "Proxy is reachable. Public IP: "
  curl -fsS --max-time 15 --proxy "http://${host}:${V2RAY_PORT}" https://api.ipify.org
  echo
}