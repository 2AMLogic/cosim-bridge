#!/bin/sh
# ngspice, except that it never gets the first `resume` of a replay that
# covers more than one landing, nor anything after it. The netlist must have
# no source corners, whose stops would be counted as landings.
{
    replay=
    stops=0
    while IFS= read -r line; do
        case $line in
        'destroy all') replay=1 ;;
        'delete all') stops=0 ;;
        'stop when time = '*) stops=$((stops + 1)) ;;
        resume)
            if [ -n "$replay" ] && [ "$stops" -gt 1 ]; then
                # Read on until the engine closes the input.
                cat >/dev/null
                break
            fi
            ;;
        esac
        printf '%s\n' "$line"
    done
} | ngspice "$@"
