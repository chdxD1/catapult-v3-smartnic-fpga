#!/usr/bin/env bash
# Run on PC B: stop a running Quartus compile (build.sh + quartus_* processes). Patterns are assembled at runtime so
# that the caller's own command line (ssh ... killbuild.sh) never matches itself.
# The caller's command line may also mention tools/build.sh (e.g. "killbuild.sh; nohup tools/build.sh ..." in one ssh): never
# kill our own ancestors (pkill -A where available, else exclude the ancestor chain by hand).
q="quar"; q="${q}tus_"; b="build"; b="tools/${b}.sh"
anc=""; p=$$; while [ "$p" -gt 1 ]; do anc="$anc $p"; p=$(ps -o ppid= -p "$p" | tr -d " "); [ -z "$p" ] && break; done
kill_pat() { local sig=$1 pat=$2 pid; for pid in $(pgrep -f "$pat"); do case " $anc " in *" $pid "*) ;; *) kill "$sig" "$pid" 2>/dev/null ;; esac; done; }
kill_pat -TERM "$b"; kill_pat -TERM "$q"; sleep 2; kill_pat -KILL "$q"
echo "remaining quartus processes: $(pgrep -f "$q" | wc -l)"
