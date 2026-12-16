#!/usr/bin/env bash
# Parallel byte-range download of one large file, with per-part resume.
# Checks: every part has exactly its byte count (a server that ignores Range gives an oversized part and fails),
# the joined file has Content-Length bytes, and, if given, its SHA256 (see data/SHA256SUMS_*.txt).
# usage: fetch_ranged.sh <url> <out_file> [parts=8] [sha256]
set -euo pipefail
url=$1; out=$2; n=${3:-8}; sha=${4:-}
[[ "$n" =~ ^[1-9][0-9]*$ ]] || { echo "parts must be a positive integer"; exit 1; }
size=$(curl -sIL "$url" | grep -i '^content-length' | tail -1 | tr -dc 0-9)
[ -n "$size" ] && [ "$size" -gt 0 ] || { echo "no content-length"; exit 1; }
chunk=$(( (size + n - 1) / n ))

fetch_part() {  # each attempt resumes from the bytes already on disk, so a retry never duplicates bytes
  local part=$1 s=$2 e=$3 want=$(( $3 - $2 + 1 )) have
  for attempt in 1 2 3 4 5 6 7 8; do
    have=$( [ -f "$part" ] && stat -c %s "$part" || echo 0 )
    [ "$have" -eq "$want" ] && return 0
    [ "$have" -gt "$want" ] && { echo "$part: $have > $want bytes (server ignored Range?); part removed"; rm -f "$part"; return 1; }
    curl -sfL -r "$(( s + have ))-$e" "$url" >> "$part" || sleep $(( attempt * 2 ))
  done
  have=$(stat -c %s "$part"); [ "$have" -eq "$want" ] || { echo "$part: $have != $want bytes"; return 1; }
}

pids=()
for i in $(seq 0 $((n - 1))); do
  s=$(( i * chunk )); e=$(( s + chunk - 1 )); [ $e -ge $size ] && e=$(( size - 1 ))
  [ $s -gt $e ] && { : > "$out.part$i.of$n.$size"; continue; }
  fetch_part "$out.part$i.of$n.$size" $s $e & pids+=($!)
done
for p in "${pids[@]}"; do wait "$p" || { echo "a part failed; parts kept for resume"; exit 1; }; done
parts=(); for i in $(seq 0 $((n - 1))); do parts+=("$out.part$i.of$n.$size"); done  # name binds parts to this n and size
cat "${parts[@]}" > "$out"
got=$(stat -c %s "$out"); [ "$got" -eq "$size" ] || { echo "size mismatch $got != $size"; exit 1; }
if [ -n "$sha" ]; then
  echo "$sha  $out" | sha256sum -c --quiet - || { echo "sha256 mismatch"; exit 1; }
fi
rm -f "${parts[@]}"; echo "ok $out $size bytes"
