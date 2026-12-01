#!/bin/bash
# usage: export.sh name...
S=/tmp/claude-1000/-home-kyo-formula-ws-src/2ce42fe3-f430-480e-b923-ae2606bdf87f/scratchpad
D=/home/kyo/master_thesis/images/drawio
Xephyr :58 -screen 1600x1200 >/dev/null 2>&1 & XPID=$!; sleep 2
for n in "$@"; do
 DISPLAY=:58 timeout 120 ~/.local/opt/drawio/squashfs-root/drawio --no-sandbox --disable-gpu -x -f pdf --crop -o $D/$n.pdf $D/$n.drawio >/dev/null 2>&1
 pdfinfo $D/$n.pdf | grep "Page size"
 pdftoppm -r 100 -png $D/$n.pdf $S/new_$n
done
kill $XPID
