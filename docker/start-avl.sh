#!/bin/sh
set -eu

if [ ! -x "$AVL_BIN" ]; then
    cache=/opt/avl-cache
    archive="$cache/avl3.52.tgz"
    work=$(mktemp -d "$cache/.build.XXXXXX")
    trap 'rm -rf "$work"' EXIT

    if [ ! -f "$archive" ]; then
        curl --fail --location --retry 3 --silent --show-error \
            https://web.mit.edu/drela/Public/web/avl/avl3.52.tgz -o "$work/avl.tgz"
        tar -tzf "$work/avl.tgz" >/dev/null
        mv "$work/avl.tgz" "$archive"
    fi

    tar -xzf "$archive" --exclude='._*' -C "$work"
    makefile=$(find "$work" -type f -path '*/bin/Makefile.gfortranDP' -print -quit)
    if [ -z "$makefile" ]; then
        echo "AVL 3.52 build files were missing from $archive" >&2
        exit 1
    fi
    source=$(dirname "$(dirname "$makefile")")
    make -C "$source/plotlib" gfortranDP
    make -C "$source/eispack" -f Makefile.gfortran
    make -C "$source/bin" -f Makefile.gfortranDP avl
    printf 'QUIT\n' | xvfb-run -a "$source/bin/avl"

    mkdir -p "$(dirname "$AVL_BIN")" "$AVL_SAMPLE_DIR"
    cp -R "$source/runs/." "$AVL_SAMPLE_DIR"
    mv "$source/bin/avl" "$AVL_BIN"
    rm -rf "$work"
    trap - EXIT
fi

exec "$@"
