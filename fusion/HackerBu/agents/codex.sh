#!/usr/bin/env bash
# Usage: agents/codex.sh <role> <effort> <sandbox> <fusion:none|read|write> [--search]
# Prompt is read from agents/prompts/<role>.md; log + final message go to agents/logs/.
set -u
ROOT=/d/mecanum-autonomous-robot/fusion/HackerBu
CODEX="/c/Program Files/WindowsApps/OpenAI.Codex_26.1023.6621.0_x64__2p2nqsd0c76g0/app/resources/codex.exe"
role=$1; effort=$2; sandbox=$3; fusion=$4; shift 4
args=(exec --skip-git-repo-check -C "$ROOT" -s "$sandbox" -c "model_reasoning_effort=\"$effort\"")
case "$fusion" in
  none)  args+=(-c 'mcp_servers.fusion.enabled=false') ;;
  read|write) args+=(-c 'mcp_servers.fusion.default_tools_approval_mode="approve"') ;;
esac
args+=(-c 'mcp_servers.blender.enabled=false' "$@" -o "$ROOT/agents/logs/$role.final.md")
"$CODEX" "${args[@]}" - < "$ROOT/agents/prompts/${PROMPT_FILE:-$role}.md" > "$ROOT/agents/logs/$role.log" 2>&1
echo "exit=$? role=$role"
