#!/usr/bin/env bash
# Set native-library threading before Python imports NumPy/OpenCV/PyTorch.
set -euo pipefail
export OMP_WAIT_POLICY="${OMP_WAIT_POLICY:-ACTIVE}"
export OPENBLAS_NUM_THREADS=1

explicit_python="$1"
shift
selected_python="$explicit_python"
if [[ -z "$selected_python" && -n "${VIRTUAL_ENV:-}" && -x "$VIRTUAL_ENV/bin/python" ]]; then
  selected_python="$VIRTUAL_ENV/bin/python"
fi
if [[ -z "$selected_python" ]]; then
  search_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
  while [[ "$search_dir" != / ]]; do
    for environment in .venv-depth .venv-depth-cuda; do
      if [[ -x "$search_dir/$environment/bin/python" ]]; then
        selected_python="$search_dir/$environment/bin/python"
        break
      fi
    done
    [[ -n "$selected_python" ]] && break
    search_dir="$(dirname -- "$search_dir")"
  done
fi
if [[ -z "$selected_python" ]]; then
  selected_python="$(command -v python3)"
fi
printf 'Depth interpreter: %s\n' "$selected_python"
exec "$selected_python" "$@"
