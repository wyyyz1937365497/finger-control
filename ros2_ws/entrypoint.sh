#!/usr/bin/env bash
# Container entrypoint: start sshd for remote debugging, then stay alive.
set -u
if [ -f /seed/authorized_keys ]; then
    mkdir -p /run/sshd /root/.ssh
    cp /seed/authorized_keys /root/.ssh/authorized_keys
    chmod 700 /root/.ssh
    chmod 600 /root/.ssh/authorized_keys
    /usr/sbin/sshd -p 2222 && echo "sshd listening on 2222" || echo "sshd failed to start"
fi
exec sleep infinity
