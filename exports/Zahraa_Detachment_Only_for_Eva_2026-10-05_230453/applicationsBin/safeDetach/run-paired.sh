#!/bin/sh
set -eu
cd -- "$(dirname -- "$0")"
exec ./safeDetach -c config-paired.xml -r "$@"
