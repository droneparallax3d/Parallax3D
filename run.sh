#!/bin/bash

RUNPATH="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
BACKEND="$RUNPATH/backend"

if [ -e "$BACKEND/venv" ]; then
    source "$BACKEND/venv/bin/activate"
elif [ -e "$RUNPATH/venv" ]; then
    source "$RUNPATH/venv/bin/activate"
fi

export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:$BACKEND/SuperBuild/install/lib
export DYLD_LIBRARY_PATH=$DYLD_LIBRARY_PATH:$BACKEND/SuperBuild/install/lib
export PYTHONPATH=$BACKEND${PYTHONPATH:+:$PYTHONPATH}

python3 "$BACKEND/run.py" "$@"
