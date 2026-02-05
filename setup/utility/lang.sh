#!/bin/bash

load_lang() {
    local script_dir="$1"
    local lang="$2"

    LANG_FILE="$script_dir/etc/i18n/${lang}.conf"
    if [ ! -f "$LANG_FILE" ]; then
        LANG_FILE="$script_dir/etc/i18n/en.conf"
    fi
}

translation() {
    local key="$1"
    local value
    value=$(grep "^${key}=" "$LANG_FILE" | cut -d= -f2-)
    echo "${value:-$key}"
}

