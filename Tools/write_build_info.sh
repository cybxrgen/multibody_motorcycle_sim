#!/usr/bin/env bash
# Writes build_info.json (git-ignored) in the project root with the exact commit of the source tree, so that a recording made from a tree WITHOUT a usable
# .git directory (an unpacked ZIP, an exported build) can still state its commit. A tree with a .git directory does not need it: the recorder reads
# .git/HEAD itself (Simulation/Debug/build_info.gd). Usage, from the repository root of a checkout that HAS git:
#     Tools/write_build_info.sh [<commit-ish, default HEAD>]
# then copy build_info.json next to project.godot of the tree that will run. It refuses to write anything that is not a full object name and never invents a value.
set -euo pipefail
cd "$(dirname "$0")/.."
rev="${1:-HEAD}"
commit="$(git rev-parse --verify --quiet "${rev}^{commit}")" || { echo "write_build_info: cannot resolve '${rev}' to a commit" >&2; exit 1; }
if ! [[ "$commit" =~ ^([0-9a-f]{40}|[0-9a-f]{64})$ ]]; then
	echo "write_build_info: '${commit}' is not a full object name" >&2
	exit 1
fi
printf '{"git_commit": "%s"}\n' "$commit" > build_info.json
echo "build_info.json written: ${commit}"
