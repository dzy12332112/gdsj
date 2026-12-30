#!/usr/bin/env bash
set -e
exec bash "$(dirname "$(readlink -f "$0")")/jetson.sh" white "$@"
