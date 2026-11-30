#!/usr/bin/bash
set -eu

if [ -d /data/data/com.termux/files/usr/bin ]; then
  export PATH="/data/data/com.termux/files/usr/bin:/usr/local/bin:/usr/bin:/system/bin:$PATH"
  export LD_LIBRARY_PATH="/data/data/com.termux/files/usr/lib:${LD_LIBRARY_PATH:-}"
fi
export GIT_TERMINAL_PROMPT=0

cd /data/openpilot

stage() {
  printf 'OPKR_GIT_%s\n' "$1" >&2
}

fetch() {
  stage FETCH
  git -c http.lowSpeedLimit=1000 -c http.lowSpeedTime=30 fetch --progress --no-tags "$@" >&2
}

fetch_branch() {
  fetch origin "+refs/heads/$1:refs/remotes/origin/$1"
}

verify_c2() {
  local commit="$1" boot target logcat
  boot=$(git show "$commit:launch_chffrplus.sh" 2>/dev/null) || return 1
  [[ "$boot" == *"/EON"* && "$boot" == *"selfdrive/hardware/eon/neos.py"* ]] || return 1
  if target=$(git show "$commit:selfdrive/hardware/eon/opkr_target" 2>/dev/null); then
    [[ "${target//[[:space:]]/}" == C2 ]]
  else
    logcat=$(git show "$commit:selfdrive/logcatd/logcatd_android.cc" 2>/dev/null) || return 1
    [[ "$logcat" == *"OPKR_INAVI_PROBE"* ]] &&
      git cat-file -e "$commit:selfdrive/assets/addon/apk/com.thinkware.inaviair.apk"
  fi
}

require_target() {
  if [ "$1" = c2 ] && ! verify_c2 "$2"; then
    stage INCOMPATIBLE
    exit 1
  fi
}

restart_after_change() {
  rm -f prebuilt
  touch /data/opkr_compiling
  sync
  stage REBOOT
  reboot >&2
}

case "$1" in
  check)
    branch=$(git symbolic-ref --quiet --short HEAD)
    local_commit=$(git rev-parse HEAD)
    fetch_branch "$branch"
    remote=$(git rev-parse "refs/remotes/origin/$branch^{commit}")
    printf '%s\n' "$branch" "$local_commit" "$remote"
    if [ "$local_commit" != "$remote" ]; then
      git show "$remote:OPKR_Updates.txt" 2>/dev/null || :
    fi
    ;;
  update)
    [ "$(git symbolic-ref --quiet --short HEAD)" = "$3" ] && [ "$(git rev-parse HEAD)" = "$4" ] || {
      stage STALE
      exit 1
    }
    stage VALIDATE
    require_target "$2" "$5"
    stage APPLY
    git merge-base --is-ancestor "$4" "$5" || {
      printf '%s\n' "error: Local and remote history diverged. Use Git Reset to overwrite local changes." >&2
      exit 1
    }
    git merge-base --is-ancestor "$4" "$5" || {
      printf '%s\n' "error: Local and remote history diverged. Use Git Reset to overwrite local changes." >&2
      exit 1
    }
    git merge --ff-only "$5" >&2
    restart_after_change
    ;;
  branches)
    fetch --prune origin "+refs/heads/*:refs/remotes/origin/*"
    stage VALIDATE
    refs=$(git for-each-ref --format='%(objectname) %(refname:strip=3)' refs/remotes/origin/)
    while read -r commit branch; do
      [ -n "$branch" ] && [ "$branch" != HEAD ] || continue
      if [ "$2" != c2 ] || verify_c2 "$commit"; then
        printf '%s %s\n' "$commit" "$branch"
      fi
    done <<< "$refs"
    ;;
  checkout)
    branch=$3
    git check-ref-format "refs/heads/$branch"
    fetch --prune origin "+refs/heads/*:refs/remotes/origin/*"
    target=$(git rev-parse --verify "refs/remotes/origin/$branch^{commit}")
    stage VALIDATE
    require_target "$2" "$target"
    stage APPLY
    if ! git checkout -B "$branch" "$target" >&2; then
      stage FORCE
      # A ref and a directory with the same name cannot coexist.
      refs=$(git for-each-ref --format='%(refname:strip=2)' refs/heads/)
      current=$(git symbolic-ref --quiet --short HEAD || :)
      while read -r other; do
        if [[ "$other" == "$branch/"* || "$branch" == "$other/"* ]]; then
          if [ "$other" = "$current" ]; then
            git checkout --detach --force HEAD >&2
          fi
          git branch -D -- "$other" >&2
        fi
      done <<< "$refs"
      git checkout --force -B "$branch" "$target" >&2
      git clean -d -f -f >&2
    fi
    git remote set-branches origin "$branch"
    git branch --set-upstream-to="origin/$branch" "$branch" >&2
    restart_after_change
    ;;
  clone)
    git check-ref-format "refs/heads/$4"
    stage FETCH
    git -c http.lowSpeedLimit=1000 -c http.lowSpeedTime=30 clone --progress --no-checkout \
      --branch "$4" --single-branch -- "$3" "$5" >&2
    cd "$5"
    stage VALIDATE
    git symbolic-ref --quiet HEAD >/dev/null
    require_target "$2" HEAD
    stage APPLY
    git reset --hard HEAD >&2
    ;;
  reset)
    branch=$(git symbolic-ref --quiet --short HEAD)
    fetch_branch "$branch"
    target=$(git rev-parse "refs/remotes/origin/$branch^{commit}")
    stage VALIDATE
    require_target "$2" "$target"
    stage APPLY
    git reset --hard "$target" >&2
    git clean -d -f -f >&2
    restart_after_change
    ;;
  history)
    git log --date=human --pretty=format:'%H, %ad : %s' -n 30
    ;;
  restore)
    target=$(git rev-parse --verify "$2^{commit}")
    [ "$target" = "$2" ] && git merge-base --is-ancestor "$target" HEAD || {
      stage STALE
      exit 1
    }
    stage APPLY
    git reset --hard "$target" >&2
    git clean -d -f -f >&2
    restart_after_change
    ;;
  *) exit 2 ;;
esac
