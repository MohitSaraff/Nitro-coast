#!/bin/sh
# Rebuilds playlist.js from the audio files in this folder. Run it after adding or removing songs: sh music/update.sh
cd "$(dirname "$0")" || exit 1
{
  echo '// Songs on COAST FM. Made by update.sh, run it again after changing this folder.'
  echo 'window.PD_PLAYLIST = ['
  for f in *.mp3 *.m4a *.aac *.ogg *.opus *.wav *.flac; do
    [ -f "$f" ] && printf '  "%s",\n' "$(printf '%s' "$f" | sed 's/[\\"]/\\&/g')"
  done
  echo '];'
} > playlist.js
echo "playlist.js: $(grep -c '^  "' playlist.js) songs"
