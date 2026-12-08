# 2026-12-08: jsync, sourced by jetson_lib.sh (kept apart so tests can source it with a stand-in jssh and HW_REPO).
# the repo's tracked files to ~/forklift on the Jetson (uncommitted edits included, like the ws1 pytest wrapper).
# Guard (lead 2026-12-08, after #831): a calibration step on the Jetson writes its measurement into config/real; a sync
# before that file is brought back, committed and merged would overwrite it. Each sync leaves the hashes of the
# config/real files it wrote in ~/forklift/.jsync_config.sha256; the next one refuses (exit 3, nothing copied) when a
# Jetson file differs from that list and from this checkout's file. JSYNC_OVERWRITE_CONFIG=1 overwrites anyway.
# Without a list (the first sync since this guard) it syncs and writes one.
jsync() {
  local here drift lost=() line path sum
  here="$(cd "$HW_REPO" && git ls-files -z -- config/real | xargs -0 -r sha256sum)"
  drift="$(jssh 'cd ~/forklift 2>/dev/null || exit 0; test -f .jsync_config.sha256 || exit 0
    sha256sum --quiet -c .jsync_config.sha256 2>/dev/null | sed -n "s/: FAILED.*//p" | while IFS= read -r f; do
      if [ -f "$f" ]; then sha256sum "$f"; else echo "missing  $f"; fi; done')"
  while IFS= read -r line; do
    [[ -z "$line" ]] && continue
    path="${line#*  }"; sum="${line%%  *}"
    grep -qxF "$sum  $path" <<<"$here" || lost+=("$path")
  done <<<"$drift"
  if (( ${#lost[@]} )) && [[ "${JSYNC_OVERWRITE_CONFIG:-}" != 1 ]]; then
    echo "jsync: refused -- the Jetson changed ${lost[*]} since the last sync and this checkout does not have it" \
         "(a measurement not committed yet?). Copy it back, commit and merge, then sync; or JSYNC_OVERWRITE_CONFIG=1" \
         "to overwrite it. Nothing was copied." >&2
    return 3
  fi
  (cd "$HW_REPO" && git ls-files -z | tar --null -T - -cf -) | jssh 'mkdir -p ~/forklift && tar -xf - -C ~/forklift'
  printf '%s\n' "$here" | jssh 'cat > ~/forklift/.jsync_config.sha256'
}
