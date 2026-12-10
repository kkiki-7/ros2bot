#!/usr/bin/env bash
# Check/reuse only. Never starts, deletes, stops or restarts a container.
exec /usr/bin/python3 -I -B /usr/local/libexec/fishbot-agent-launcher.py "$@"
