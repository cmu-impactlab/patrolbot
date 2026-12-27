---
title: "Historical layout: Raspberry Pi"
description: Where to find current repository, bind mount and recovery requirements after a Pi layout change.
search:
  exclude: true
---

# Raspberry Pi home layout

**Superseded site example.** A previous installation moved diagnostics and
build workspaces away from deployment trees. It kept mount sources stable
and used a compatibility link for backups. Neither those paths nor the
one-time move manifest form a portable restore procedure.

Use the [repository map](../internals/repository-structure.md) for source
locations. Before changing a host layout, resolve actual bind mounts,
service working directories, symlinks and persistent storage against the
[deployment requirements](robot-deployment.md). Keep a separately verified
[rollback set](updates.md) outside the trees being replaced.
