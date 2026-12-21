#!/bin/sh
# AudioConverter launcher for macOS (and Linux, if a Linux build is present).
# Usage:  ./audioconv.sh movie.mov      (or: sh audioconv.sh movie.mov)
DIR="$(cd "$(dirname "$0")" && pwd)"

case "$(uname -s)" in
    Darwin) EXE="$DIR/bin/macos-universal/audioconv" ;;
    Linux)  EXE="$DIR/bin/linux-x64/audioconv" ;;
    *)      echo "audioconv: unsupported operating system '$(uname -s)'" >&2; exit 1 ;;
esac

if [ ! -f "$EXE" ]; then
    echo "audioconv: the program was not found at '$EXE'." >&2
    echo "Make sure the whole AudioConverter folder was copied, including the bin folder." >&2
    exit 1
fi

# Files copied from a zip or the internet can lose the executable bit or be
# quarantined by macOS Gatekeeper; fix both silently.
[ -x "$EXE" ] || chmod +x "$EXE" 2>/dev/null
if [ "$(uname -s)" = "Darwin" ]; then
    xattr -d com.apple.quarantine "$EXE" 2>/dev/null || true
fi

exec "$EXE" "$@"
