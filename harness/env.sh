# Sourced by the harness scripts. FV is ForeverValidator's src/ directory; FV_ROOT the checkout.
# Default: the pinned checkout made by scripts/fetch-fv.sh.
_here=$(cd "$(dirname "$0")" && pwd)
FV_ROOT=${FV_ROOT:-$_here/../third_party/ForeverValidator}
FV=${FV:-$FV_ROOT/src}
if [ ! -d "$FV" ]; then
  echo "ForeverValidator not found at $FV: run scripts/fetch-fv.sh or set FV_ROOT" >&2
  exit 1
fi
