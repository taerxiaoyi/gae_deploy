#!/bin/bash

load_runtime_conf() {
    local script_dir="$1"
    local conf_file="${script_dir}/etc/runtime.conf"

    declare -gA RUNTIME
    RUNTIME=()

    if [ ! -f "$conf_file" ]; then
        echo "[WARN] runtime.conf not found, using defaults"
        return 0
    fi

    while IFS='=' read -r key value; do
        [[ -z "$key" || "$key" =~ ^[[:space:]]*# ]] && continue

        key="$(echo "$key" | xargs)"
        value="$(echo "$value" | xargs)"

        RUNTIME["$key"]="$value"
    done < "$conf_file"

    TASK_NAME="${RUNTIME[TASK]:-g1_stable_mocap}"
    TOPIC_TYPE="${RUNTIME[TOPIC_TYPE]:-rt}"
    LANG_TYPE="${RUNTIME[LANG_TYPE]:-zh}"
}

