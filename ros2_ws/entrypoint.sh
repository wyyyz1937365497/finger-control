#!/usr/bin/env bash
# Container entrypoint: start sshd for remote debugging, then stay alive.
set -e
if [ -f /root/.ssh/authorized_keys ]; then
    mkdir -p /run/sshd /root/.ssh
    chmod 700 /root/.ssh
    chmod 600 /root/.ssh/authorized_keys
    /usr/sbin/sshd -p 2222
    echo "sshd listening on 2222"
fi
exec sleep infinity
