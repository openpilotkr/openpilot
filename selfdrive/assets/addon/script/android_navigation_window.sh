#!/system/bin/sh

unset LD_LIBRARY_PATH
PATH=/system/bin:/system/xbin:/usr/bin:$PATH
export PATH

action=$1
provider=$2
cold=${3:-0}
destination=${4:-}
am=/system/bin/am
case "$provider" in
  inavi) activity=com.thinkware.inaviair/com.thinkware.inaviair.UIActivity ;;
  waze) activity=com.waze/com.waze.MainActivity ;;
  *) exit 2 ;;
esac
package=${activity%/*}

read_stacks() {
  stacks=$("$am" stack list) || return 1
  geometry=$(printf '%s\n' "$stacks" |
    sed -n 's/^Stack id=0 bounds=\[0,0\]\[\([0-9]*\),\([0-9]*\)\] displayId=0$/\1 \2/p')
  set -- $geometry
  [ "$#" = 2 ] && [ "$1" -gt "$2" ] && [ "$2" -gt 0 ] || return 1
  width=$1
  height=$2
}

find_task() {
  id=
  task=
  shared=0
  while read -r line; do
    case "$line" in
      'Stack id='*)
        if [ -n "$task" ]; then
          printf '%s %s %s\n' "$id" "$task" "$shared"
          return 0
        fi
        id=${line#Stack id=}
        id=${id%% *}
        case "$line" in *' displayId=0') ;; *) id= ;; esac
        shared=0
        ;;
      'taskId='*": $package/"*)
        if [ -n "$id" ]; then
          task=${line#taskId=}
          task=${task%%:*}
        fi
        ;;
      'taskId='*) shared=1 ;;
    esac
  done <<EOF
$stacks
EOF
  [ -n "$task" ] || return 1
  printf '%s %s %s\n' "$id" "$task" "$shared"
}

set_left_edge() {
  left=$1
  target=$(find_task) || return 1
  set -- $target
  if [ "$3" = 1 ] || [ "$1" = 0 ]; then
    "$am" task resize "$2" "$left" 0 "$width" "$height" || return 1
    read_stacks || return 1
    target=$(find_task) || return 1
    set -- $target
  fi
  [ "$3" = 0 ] && [ "$1" != 0 ] || return 1
  "$am" stack resize "$1" "$left" 0 "$width" "$height" || return 1
  info=$("$am" stack info "$1") || return 1
  case "$info" in *"bounds=[$left,0][$width,$height]"*) return 0 ;; *) return 1 ;; esac
}

focused_task() {
  dumpsys window windows | sed -n 's/^ *mFocusedApp=.* t\([0-9][0-9]*\)[ }].*$/\1/p'
}

restore_focused_app() {
  # Android 6 can launch an activity in the focused iNavi stack. Move its task
  # back to the display's full-screen stack without restarting the activity.
  compact=0
  tasks=
  while read -r line; do
    case "$line" in
      'Stack id='*"bounds=[$((width - 1)),0][$width,$height] displayId=0"|\
      'Stack id='*"bounds=[$((width / 2)),0][$width,$height] displayId=0") compact=1 ;;
      'Stack id='*) compact=0 ;;
      'taskId='*": $package/"*) ;;
      'taskId='*)
        if [ "$compact" = 1 ]; then
          task=${line#taskId=}
          tasks="$tasks ${task%%:*}"
        fi
        ;;
    esac
  done <<EOF
$stacks
EOF
  [ -n "$tasks" ] || return 0
  focused=$(focused_task)
  [ -n "$focused" ] || return 0
  case " $tasks " in
    *" $focused "*) "$am" stack movetask "$focused" 0 true ;;
  esac
}

start_activity() {
  output=$("$am" start "$@" -n "$activity" 2>&1) || {
    printf '%s\n' "$output" >&2
    return 1
  }
  case "$output" in
    *Error:*|*Exception*|*'Status: timeout'*) printf '%s\n' "$output" >&2; return 1 ;;
    *) return 0 ;;
  esac
}

send_destination() {
  [ "$provider" = inavi ] || return 1
  case "$destination" in
    geo:[0-9]*,[0-9]*) ;;
    *) return 1 ;;
  esac
  latitude=${destination#geo:}
  longitude=${latitude#*,}
  latitude=${latitude%,*}
  case "$latitude$longitude" in *[!0-9.]*) return 1 ;; esac
  target=$(find_task) || return 1
  set -- $target
  focused=$(focused_task)
  [ -z "$focused" ] || [ "$focused" = "$2" ] || return 75
  [ "$3" = 0 ] && [ "$1" != 0 ] || return 1
  info=$("$am" stack info "$1") || return 1
  case "$info" in
    *"bounds=[$((width / 2)),0][$width,$height]"*) ;;
    *) return 1 ;;
  esac
  # Use iNavi's WGS84 destination and direct-guidance options in its existing task.
  start_activity -W -f 0x34000000 --ez IS_EXTERN true --ei RUN_TYPE 1001 --ei POINT_TYPE 3003 \
    --es POINT_DEST_X "$longitude" --es POINT_DEST_Y "$latitude" --ez KEY_DIRECT_GUIDE_START true
}

if [ "$action" = stop ]; then
  # Force-stop also removes iNavi's activities and overlay windows.
  exec "$am" force-stop "$package"
fi

read_stacks || exit 1
case "$action" in
  open)
    # A cold launch can cover the camera briefly, so allow it only in previews.
    if ! find_task >/dev/null; then
      [ "$cold" = 1 ] && start_activity -W && read_stacks || exit 1
    fi
    if ! set_left_edge "$((width / 2))" || ! start_activity; then
      read_stacks
      set_left_edge "$((width - 1))"
      exit 1
    fi
    ;;
  destination) send_destination ;;
  restore) restore_focused_app ;;
  close)
    if find_task >/dev/null; then set_left_edge "$((width - 1))"; fi
    ;;
  background)
    if ! find_task >/dev/null; then start_activity -W && read_stacks || exit 1; fi
    set_left_edge "$((width - 1))" && start_activity
    ;;
  full)
    if find_task >/dev/null; then set_left_edge 0 || exit 1; fi
    start_activity
    ;;
  *) exit 2 ;;
esac
