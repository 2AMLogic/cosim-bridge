#!/bin/sh
# Swallow the second resume in a single exchange to stall a multi-landing replay.
{
    resumes=0
    while IFS= read -r line; do
        case $line in
        'echo @@'*) resumes=0 ;;
        resume)
            resumes=$((resumes + 1))
            if [ "$resumes" -eq 2 ]; then
                # Read on until the engine closes the input.
                cat >/dev/null
                break
            fi
            ;;
        esac
        printf '%s\n' "$line"
    done
} | ngspice "$@"
