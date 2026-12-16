#!/bin/bash

docker run \
    --rm --user "$(id -u):$(id -g)" \
    -v "$PWD/results:/work/src/results" \
    -v "$PWD/figures:/work/src/figures" \
    awn-ntn python3 run_campaign.py main --jobs 16
