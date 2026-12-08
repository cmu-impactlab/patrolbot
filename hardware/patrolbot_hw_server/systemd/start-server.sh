#!/bin/sh
# Keep the wait in the main process: systemd 229 cannot suppress pre-start retries.
PATH=/usr/sbin:/usr/bin:/sbin:/bin
export PATH

# GNU timeout kills the inspection group, including stuck descendants.
# Xenial calls it timeout; newer Ubuntu can install it as gnutimeout.
deadline_command=timeout
if command -v gnutimeout >/dev/null 2>&1; then
    deadline_command=gnutimeout
fi

if ! "$deadline_command" -s KILL 20 /bin/sh -c '
    until listeners=$(ss -4 -lnt) && printf "%s\n" "$listeners" | awk '\''
        $1 == "LISTEN" && ($4 == "127.0.0.1:7000" ||
                           $4 == "0.0.0.0:7000" || $4 == "*:7000") { found = 1 }
        END { exit !found }
    '\''; do
        sleep 1
    done
'; then
    echo 'No IPv4 listener for 127.0.0.1:7000 within 20s; server not started' >&2
    exit 75
fi

exec /home/ros/patrolbot_hw_server/patrolbot_server -rh 127.0.0.1 -rrtp 7000
