#!/usr/bin/env bash
set -euo pipefail
here="$(cd -- "$(dirname -- "$0")" && pwd -P)"
out="$1"
mkdir "$out"
printf 'station\tcase\tmethod\texit_code\n' >"$out/status.tsv"
failed=0
for station in low high; do
  for trial in nominal retreat offset; do
    for method in dls pinv trf; do
      name="$station-$trial-$method"
      printf 'Running %s\n' "$name"
      status=0
      bash "$here/run_vm.sh" "$out/$name" --auto --station "$station" \
        --ik-case "$trial" --ik "$method" || status=$?
      printf '%s\t%s\t%s\t%s\n' "$station" "$trial" "$method" "$status" >>"$out/status.tsv"
      if [[ "$status" -ne 0 ]]; then
        failed=$((failed+1))
      fi
    done
  done
done
printf 'Comparison logs: %s (%s of 18 runs did not pass)\n' "$out" "$failed"
[[ "$failed" -eq 0 ]]
