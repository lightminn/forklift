# 2026-12-08: jsync, sourced by jetson_lib.sh (kept apart so tests can source it with a stand-in jssh and HW_REPO).
# The repo's tracked files to ~/forklift on the Jetson (uncommitted edits included, like the ws1 pytest wrapper).
# Guard (lead 2026-12-08, after #831): a calibration step on the Jetson writes its measurement into config/real; a sync
# before that file is brought back, committed and merged would overwrite it. Each sync leaves the hashes of the
# config/real files it wrote in ~/forklift/.jsync_config.sha256. The next sync refuses (exit 3, nothing copied) when a
# Jetson config/real file this checkout tracks differs from this checkout's file, differs from that list (or there is
# no list yet: an existing install before its first guarded sync), and is not a committed version of that file in this
# checkout's history: with a list, one committed after the version it names -- a file put on the Jetson by hand on a
# truck day, merged, and since replaced on main (2026-12-21: vehicle.yaml, lidar.yaml). An older version is refused: it
# may be a fresh measurement that came out as an old one did (Codex P2). With no list, any committed version.
# A Jetson without ~/forklift is set up as is.
# JSYNC_OVERWRITE_CONFIG=1 overwrites anyway. A check or copy that fails, or a list that is empty or not hash lines,
# is exit 1 (never reported as synced); the list is replaced atomically.
jsync() {
  local here check lost=() line path sum mode="" ended=0 st listed=""
  here="$(cd "$HW_REPO" && git ls-files -z -- config/real | xargs -0 -r sha256sum)" \
    || { echo "jsync: cannot hash this checkout's config/real" >&2; return 1; }
  # POSIX sh on the Jetson whatever its login shell: STATE fresh|nolist|list, then "sum  path" lines, then END
  check="$(jssh 'sh -s' <<'REMOTE'
cd "$HOME/forklift" 2>/dev/null || { echo "STATE fresh"; echo END; exit 0; }
if [ ! -f .jsync_config.sha256 ]; then
  echo "STATE nolist"
  if [ -d config/real ]; then find config/real -type f -exec sha256sum {} + || exit 1; fi
else
  [ -r .jsync_config.sha256 ] && [ -s .jsync_config.sha256 ] || exit 1
  # every line a hash line: grep -v finds none (1); a stray line (0) or a read error (2) stops the check
  grep -qv '^[0-9a-f]\{64\}  config/real/' .jsync_config.sha256; [ $? -eq 1 ] || exit 1
  echo "STATE list"
  sha256sum -c .jsync_config.sha256 > .jsync_check.tmp 2>/dev/null; rc=$?
  [ "$rc" -le 1 ] || exit 1                       # 0 all match, 1 some differ or are gone; more: not checked
  sed -n 's/: FAILED.*//p' .jsync_check.tmp > .jsync_drift.tmp || exit 1
  while IFS= read -r f; do
    grep "  $f\$" .jsync_config.sha256 | sed 's/^/LISTED /'
    if [ -f "$f" ]; then sha256sum "$f" || exit 1; else echo "missing  $f"; fi
  done < .jsync_drift.tmp
  rm -f .jsync_drift.tmp .jsync_check.tmp
fi
echo END
REMOTE
)" || { echo "jsync: the Jetson's config/real check failed (ssh or the check itself); nothing was copied" >&2; return 1; }
  while IFS= read -r line; do
    case "$line" in
      "STATE "*) mode="${line#STATE }"; continue;;
      END) ended=1; continue;;
      "LISTED "*) line="${line#LISTED }"; listed="${line%%  *}"; continue;;  # of the file on the next line
      "") continue;;
    esac
    path="${line#*  }"; sum="${line%%  *}"
    grep -q "  ${path}\$" <<<"$here" || continue      # not tracked here: the copy does not touch it
    grep -qxF "$sum  $path" <<<"$here" && continue
    if _jsync_committed "$path" "$sum" "$listed"; then continue; fi
    lost+=("$path")
  done <<<"$check"
  if [[ "$ended" != 1 || -z "$mode" ]]; then
    echo "jsync: the Jetson's config/real check did not finish; nothing was copied" >&2
    return 1
  fi
  if (( ${#lost[@]} )) && [[ "${JSYNC_OVERWRITE_CONFIG:-}" != 1 ]]; then
    local why="changed ${lost[*]} since the last sync"
    [[ "$mode" == nolist ]] && why="has ${lost[*]} different from this checkout and no list of the last sync"
    echo "jsync: refused -- the Jetson $why (a measurement not committed yet?). Copy it back, commit and merge," \
         "then sync; or JSYNC_OVERWRITE_CONFIG=1 to overwrite it. Nothing was copied." >&2
    return 3
  fi
  (cd "$HW_REPO" && git ls-files -z | tar --null -T - -cf -) | jssh 'mkdir -p ~/forklift && tar -xf - -C ~/forklift'
  st=("${PIPESTATUS[@]}")
  if [[ "${st[0]}" != 0 || "${st[1]}" != 0 ]]; then
    echo "jsync: the copy failed (pack ${st[0]}, ssh/unpack ${st[1]})" >&2
    return 1
  fi
  printf '%s\n' "$here" | jssh 'cat > ~/forklift/.jsync_config.sha256.tmp && mv -f ~/forklift/.jsync_config.sha256.tmp ~/forklift/.jsync_config.sha256' \
    || { echo "jsync: copied, but the list of what was synced was not written" >&2; return 1; }
}

# whether sha256 $2 is a committed version of $1 in this checkout's history, newer than the version $3 when given
# ($3 not in the history either, a sync of an uncommitted file: no)
_jsync_committed() {
  local c s newer=1
  while IFS= read -r c; do
    s="$(cd "$HW_REPO" && git show "$c:$1" 2>/dev/null | sha256sum | cut -d' ' -f1)"
    [[ -n "${3:-}" && "$s" == "$3" ]] && return "$newer"
    if [[ "$s" == "$2" ]]; then
      [[ -z "${3:-}" ]] && return 0
      newer=0
    fi
  done < <(cd "$HW_REPO" && git log --topo-order --format=%H -- "$1")
  return 1
}
