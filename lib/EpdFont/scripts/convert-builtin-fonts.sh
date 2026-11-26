#!/bin/bash
# Regenerates the 8 built-in font headers MicroSlate uses (src/ui_renderer.cpp).
# Font IDs are fixed in src/config.h, so no ID script is needed.

set -e

cd "$(dirname "$0")"

for size in 12 14 16; do
  for style in Regular Bold; do
    font_name="notosans_${size}_$(echo $style | tr '[:upper:]' '[:lower:]')"
    python fontconvert.py $font_name $size ../builtinFonts/source/NotoSans/NotoSans-${style}.ttf --2bit > ../builtinFonts/${font_name}.h
    echo "Generated ../builtinFonts/${font_name}.h"
  done
done

for style in Regular Bold; do
  font_name="ubuntu_10_$(echo $style | tr '[:upper:]' '[:lower:]')"
  python fontconvert.py $font_name 10 ../builtinFonts/source/Ubuntu/Ubuntu-${style}.ttf > ../builtinFonts/${font_name}.h
  echo "Generated ../builtinFonts/${font_name}.h"
done
