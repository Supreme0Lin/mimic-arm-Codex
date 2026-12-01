#!/usr/bin/env bash
# 只在显式传入 flash 时烧录；build 不访问实际串口。
set -euo pipefail
project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
action="${1:-build}"
case "$action" in
    build)
        if (( $# > 1 )); then
            echo 'Usage: bash tools/uart0_firmware.sh build' >&2
            exit 2
        fi
        actions=(build)
        ;;
    flash)
        if (( $# != 2 )) || [[ -z "$2" ]]; then
            echo 'Usage: bash tools/uart0_firmware.sh flash /dev/serial/by-id/...' >&2
            exit 2
        fi
        actions=(-p "$2" build flash)
        ;;
    *)
        echo 'Usage: bash tools/uart0_firmware.sh {build|flash PORT}' >&2
        exit 2
        ;;
esac
if ! command -v idf.py >/dev/null 2>&1; then
    echo 'Activate ESP-IDF before running this script.' >&2
    exit 1
fi
exec idf.py -C "$project_root/controller" -B "$project_root/controller/build-uart0" \
    -D "SDKCONFIG=$project_root/controller/sdkconfig.uart0" \
    -D "SDKCONFIG_DEFAULTS=$project_root/controller/sdkconfig.defaults;$project_root/controller/sdkconfig.defaults.uart0" \
    "${actions[@]}"
