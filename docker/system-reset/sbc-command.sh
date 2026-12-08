#!/bin/sh
# Install as the forced command of a dedicated Pi reset SSH key on the SBC.
# No caller-controlled arguments, paths, environment or shell text are executed.
set -eu
PATH=/usr/sbin:/usr/bin:/sbin:/bin
export PATH
export XDG_RUNTIME_DIR="/run/user/$(/usr/bin/id -u)"
case "${SSH_ORIGINAL_COMMAND:-}" in
    status) exec /bin/systemctl --user show patrolbot-server.service --property=LoadState ;;
    restart) ;;
    *) echo 'Only reset service status and restart are permitted' >&2; exit 64 ;;
esac

# Match the startup wrapper: use GNU timeout's process-group deadline.
deadline_command=timeout
if command -v gnutimeout >/dev/null 2>&1; then
    deadline_command=gnutimeout
fi

if ! "$deadline_command" -s KILL 40 /bin/sh -eu -c '
    service_pid() {
        state=$(/bin/systemctl --user show patrolbot-server.service --property=ActiveState --property=MainPID) || return 1
        printf "%s\n" "$state" | awk '\''
            /^ActiveState=active$/ { active = 1 }
            /^MainPID=[1-9][0-9]*$/ { split($0, fields, "="); pid = fields[2] }
            END { if (active && pid) print pid; else exit 1 }
        '\''
    }
    /bin/systemctl --user restart patrolbot-server.service
    pid=$(service_pid) || exit 1
    while :; do
        before=$(service_pid) && [ "$before" = "$pid" ] || exit 1
        ready=0
        if listeners=$(ss -4 -lntp) && printf "%s\n" "$listeners" | awk -v pid="$pid" '\''
            $1 == "LISTEN" && $4 ~ /:7272$/ {
                if ($4 == "10.0.0.1:7272" || $4 == "0.0.0.0:7272" || $4 == "*:7272") found = 1
                owners = 0
                line = $0
                while (match(line, /pid=[0-9]+,/)) {
                    owner = substr(line, RSTART + 4, RLENGTH - 5)
                    if (owner != pid) bad = 1
                    owners++
                    line = substr(line, RSTART + RLENGTH)
                }
                if (!owners) bad = 1
            }
            END { exit !(found && !bad) }
        '\''; then
            ready=1
        fi
        after=$(service_pid) && [ "$after" = "$pid" ] || exit 1
        [ "$ready" = 1 ] && exit 0
        sleep 1
    done
'; then
    echo 'SBC restart did not establish an active service owning IPv4 10.0.0.1:7272 within 40s' >&2
    exit 75
fi
