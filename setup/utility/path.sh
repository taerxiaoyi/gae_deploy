#!/bin/bash

resolve_script_dir() {
    local SOURCE="${BASH_SOURCE[1]}"
    while [ -h "$SOURCE" ]; do
        local DIR
        DIR="$(cd -P "$(dirname "$SOURCE")" >/dev/null 2>&1 && pwd)"
        SOURCE="$(readlink "$SOURCE")"
        [[ $SOURCE != /* ]] && SOURCE="$DIR/$SOURCE"
    done

    cd -P "$(dirname "$SOURCE")" >/dev/null 2>&1 && pwd
}

