#!/usr/bin/env bash
set -eo pipefail

SESSION="${SESSION:-pnz_franka}"
MODE="${1:-dry-run}"

case "${MODE}" in
  dry-run|confirm|auto)
    ;;
  *)
    echo "Usage: $0 [dry-run|confirm|auto]"
    exit 2
    ;;
esac

if ! command -v tmux >/dev/null 2>&1; then
  echo "tmux is not installed. Use the individual start_t*.sh scripts instead."
  exit 1
fi

if tmux has-session -t "${SESSION}" 2>/dev/null; then
  echo "tmux session '${SESSION}' already exists."
  echo "Attach with: tmux attach -t ${SESSION}"
  exit 1
fi

tmux new-session -d -s "${SESSION}" -n t1_moveit "/home/data/pnz/workspace/start_t1_moveit.sh"
tmux new-window -t "${SESSION}" -n t2_realsense "/home/data/pnz/workspace/start_t2_realsense.sh"
tmux new-window -t "${SESSION}" -n t3_anygrasp "/home/data/pnz/workspace/start_t3_anygrasp_server.sh"

case "${MODE}" in
  dry-run)
    T4_CMD="/home/data/pnz/workspace/start_t4_dry_run.sh"
    ;;
  confirm)
    T4_CMD="/home/data/pnz/workspace/start_t4_grasp_confirm.sh"
    ;;
  auto)
    T4_CMD="/home/data/pnz/workspace/start_t4_grasp_auto.sh"
    ;;
esac

tmux new-window -t "${SESSION}" -n t4_control "echo 'Waiting 8s for other services...'; sleep 8; ${T4_CMD}; exec bash"

echo "Started tmux session: ${SESSION}"
echo "Attach with: tmux attach -t ${SESSION}"
echo "Windows: t1_moveit, t2_realsense, t3_anygrasp, t4_control"
