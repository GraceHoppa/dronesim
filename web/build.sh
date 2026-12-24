#!/bin/sh
# Builds a single self-contained dronesim.html: the C core as WebAssembly inside one page. Needs clang and lld.
set -e
web=$(cd "$(dirname "$0")" && pwd); src=${SRC:-$web/..}; out=${1:-$src/dronesim.html}
tmp=$(mktemp -d); trap 'rm -r "$tmp"' EXIT
for h in stdio stdlib string math ctype; do echo '#include "shim.h"' > "$tmp/$h.h"; done
clang --target=wasm32 -std=c99 -O2 -fno-math-errno -ffunction-sections -nostdlibinc -Wall -Wextra \
    -I"$tmp" -I"$web" -I"$src/src" -c "$src/src/sim.c" -o "$tmp/sim.o"
clang --target=wasm32 -std=c99 -O2 -ffunction-sections -nostdlibinc -Wall -Wextra \
    -I"$tmp" -I"$web" -I"$src/src" -c "$src/src/cfg.c" -o "$tmp/cfg.o"
clang --target=wasm32 -std=c99 -O2 -fno-builtin -nostdlibinc -Wall -Wextra \
    -I"$tmp" -I"$web" -I"$src/src" -c "$web/web.c" -o "$tmp/web.o"
wasm-ld --no-entry --gc-sections --allow-undefined --export=memory -z stack-size=262144 \
    -o "$tmp/core.wasm" "$tmp/sim.o" "$tmp/cfg.o" "$tmp/web.o"
base64 -w0 "$tmp/core.wasm" > "$tmp/core.b64"
awk -v wasm="$tmp/core.b64" -v ini="$src/klaudewerk.ini" '
    /@@WASM@@/ { getline b < wasm; i = index($0, "@@WASM@@"); print substr($0, 1, i - 1) b substr($0, i + 8); next }
    /@@INI@@/  { while ((getline l < ini) > 0) print l; next }
    { print }' "$web/page.html" > "$out"
echo "built $out ($(wc -c < "$out") bytes)"
