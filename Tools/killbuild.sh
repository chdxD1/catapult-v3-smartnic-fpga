#!/usr/bin/env bash
# Stop a running Quartus compile (build.sh + quartus_* processes). Patterns are assembled at runtime so
# that the caller's own command line (ssh ... killbuild.sh) never matches itself.
q="quar"; q="${q}tus_"; b="build"; b="tools/${b}.sh"
pkill -f "$b" 2>/dev/null; pkill -f "$q" 2>/dev/null; sleep 2; pkill -9 -f "$q" 2>/dev/null
echo "remaining quartus processes: $(pgrep -f "$q" | wc -l)"
