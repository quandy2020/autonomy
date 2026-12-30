# Security Policy

## Scope

Security issues in Autonomy are particularly sensitive for components that touch physical actuators, network bridges, or fleet software delivery:

- **Autoloop Safety & OTA:** `autoloop/autoloop/robot/safety/` (`SafetyMonitor`, `SafetyLatch`, hash chain) and Ed25519 signature verification / model sync.
- **Autoviz & Autolink Bridge:** WebSocket/WSS transport, token authentication, remote parameter writes, service call whitelists, and `asset://` / `package://` path traversal checks.
- **Autodriver Hardware HAL:** Chassis command gates (`/cmd_vel` watchdog, mode transitions).
- **Ansible Deployment:** Secrets handling, systemd service privileges, and release tarball verification.

## Supported Versions

Security fixes are applied to the active development branches (`feature/library` and `main`).

## Reporting a Vulnerability

**Please do not report security vulnerabilities through public GitHub issues.**

Instead, please report them privately via:

1. GitHub Private Vulnerability Reporting (Security tab → *Report a vulnerability*), or
2. Email the maintainer at `quandy2020@126.com` with the subject prefix `[SECURITY] autonomy: ...`.

Include:
- Affected component/package and commit SHA
- Reproduction steps or proof-of-concept
- Potential impact (e.g., unsafe motion command injection, OTA signature bypass, path traversal)

We aim to acknowledge reports within **72 hours** and coordinate disclosure once a fix is ready.
