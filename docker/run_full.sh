#!/usr/bin/env bash
# All cases of docker/REPLICATION_LOG.md (about 2 h on 3 CPUs). Set OUT to a mounted folder to keep the CSV files.
set -eu
MODE=full exec bash "$(dirname "$0")/run_demo.sh"
