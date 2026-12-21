#!/usr/bin/env bash
# Renders splash_background.svg to splash_studio@2x.png.
#
#   render.sh <folder with SpaceGrotesk[wght].ttf>
#
# Needs rsvg-convert (librsvg) and fontconfig. Inter comes from fonts/; Space
# Grotesk is only used here, so it is not in the repository:
#   https://github.com/google/fonts/tree/main/ofl/spacegrotesk
# Only these two folders are visible to the renderer, so a missing font shows
# up as an error instead of a silent fallback.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
grotesk="$(cd "${1:?usage: render.sh <folder with Space Grotesk>}" && pwd)"
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/fonts.conf" <<XML
<?xml version="1.0"?><!DOCTYPE fontconfig SYSTEM "fonts.dtd">
<fontconfig><dir>$here/fonts</dir><dir>$grotesk</dir><cachedir>$tmp/cache</cachedir></fontconfig>
XML
export FONTCONFIG_FILE="$tmp/fonts.conf" PANGOCAIRO_BACKEND=fc
for f in "Space Grotesk" "Inter"; do
    fc-list "$f" | grep -q . || { echo "font not found: $f" >&2; exit 1; }
done
rsvg-convert -w 1920 -h 1120 "$here/splash_background.svg" -o "$here/splash_studio@2x.png"
