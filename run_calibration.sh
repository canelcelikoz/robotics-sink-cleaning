#!/bin/sh
set -eu
PROJECT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
cd "$PROJECT_DIR"

# No arguments shows help. Live capture is an explicit choice by the operator.
if [ "$#" -eq 0 ]; then
    set -- --help
fi
if [ "$1" = "--live" ]; then
    shift
    if [ ! -f .tools/calibration-java-home.txt ] || [ ! -f .tools/calibration-classpath.txt ]; then
        echo 'Java setup missing. See docs/tcp-calibration.md.' >&2
        exit 1
    fi
    JAVA_HOME=$(cat .tools/calibration-java-home.txt)
    export JAVA_HOME
    if [ ! -x "$JAVA_HOME/bin/javac" ]; then
        echo 'Configured JDK was moved or removed. See docs/tcp-calibration.md.' >&2
        exit 1
    fi
    CALIBRATION_CLASSPATH=$(cat .tools/calibration-classpath.txt)
    exec uv run --locked calibrate_tcp_xy.py \
        --sunrise-config src/main/resources/RoboticsAPI.config.xml \
        --classpath "$CALIBRATION_CLASSPATH" "$@"
fi
exec uv run --locked calibrate_tcp_xy.py "$@"
