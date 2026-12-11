#!/usr/bin/env bash
set -eo pipefail
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
execute=0
args=()
for arg in "$@"; do
    case "$arg" in
        --run) execute=1 ;;
        --help|-h) exec "$script_dir/../localization/run_localization.sh" --parking --help ;;
        *) args+=("$arg") ;;
    esac
done
if (( execute )); then
    exec "$script_dir/../vehicle/start_scout.sh" --parking "${args[@]}"
else
    exec "$script_dir/../localization/run_localization.sh" --parking "${args[@]}"
fi
