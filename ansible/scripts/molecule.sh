#!/usr/bin/env bash
# Run Molecule smoke test (requires Docker).
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${ROOT}"

if ! command -v docker >/dev/null 2>&1; then
  echo "docker not found" >&2
  exit 1
fi

if ! command -v molecule >/dev/null 2>&1; then
  echo "molecule not found. Install: pip install -r requirements-dev.txt" >&2
  exit 1
fi

if ! ansible-galaxy collection install -r "${ROOT}/requirements.yml"; then
  echo "[molecule] Galaxy returned an error; falling back to pinned official GitHub tags" >&2
  ansible-galaxy collection install --no-deps \
    git+https://github.com/ansible-collections/ansible.posix.git,2.1.0 \
    git+https://github.com/ansible-collections/community.library_inventory_filtering.git,1.1.5 \
    git+https://github.com/ansible-collections/community.docker.git,4.8.9
fi
"${ROOT}/scripts/install_collection.sh"
export ANSIBLE_COLLECTIONS_PATH="${ROOT}/.ansible/collections:${HOME}/.ansible/collections"
MOLECULE_ROLE="${MOLECULE_ROLE:-services}"
if [[ ! "${MOLECULE_ROLE}" =~ ^[a-z][a-z0-9_]*$ || ! -f "${ROOT}/molecule/roles/${MOLECULE_ROLE}/converge.yml" ]]; then
  echo "Unknown Molecule role case" >&2
  exit 1
fi
export MOLECULE_CONVERGE_PLAYBOOK="${ROOT}/molecule/roles/${MOLECULE_ROLE}/converge.yml"
export MOLECULE_PROJECT_DIRECTORY="${ROOT}"
export ANSIBLE_LOG_PATH="${TMPDIR:-/tmp}/molecule-ansible.log"
rm -f "${ANSIBLE_LOG_PATH}"
if ! molecule test -s default; then
  if [[ -s "${ANSIBLE_LOG_PATH}" ]]; then
    echo "=== [molecule] Ansible log (last 120 lines) ===" >&2
    tail -n 120 "${ANSIBLE_LOG_PATH}" >&2
  fi
  exit 1
fi
