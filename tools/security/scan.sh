#!/usr/bin/env bash
# Secret checks: local hooks (pre-commit / pre-push) and by hand.
#
#   tools/security/scan.sh staged     # pre-commit: staged changes (gitleaks) + forbidden file names
#   tools/security/scan.sh push       # pre-push: commits not yet on origin, tags included (gitleaks)
#   tools/security/scan.sh history    # whole git history, all refs (gitleaks)
#   tools/security/scan.sh selftest   # the checks must FAIL on a dummy secret / a forbidden name
#
# Secret values are never printed: the report goes to a temp file and only file / rule /
# line / commit are shown (tools/security/report.py).
set -uo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
SEC="$ROOT/tools/security"
BIN="$ROOT/tools/.bin"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT
cd "$ROOT"

# File names that must never be tracked (examples and templates are fine).
FORBIDDEN='(^|/)(\.env(\..*)?|.*\.(pem|key|p12|pfx)|id_(rsa|dsa|ecdsa|ed25519)|credentials\.json|secrets\.(h|hpp|json|ya?ml|toml))$'
ALLOWED='(\.example|\.sample|\.template|\.pub)$|(^|/)\.env\.(example|sample|template)$'

need_tools() {
  if [[ ! -x "$BIN/gitleaks" ]]; then
    "$SEC/install_tools.sh" >/dev/null || { echo "scanner のインストールに失敗した（tools/security/install_tools.sh）"; exit 1; }
  fi
}

GL=( "$BIN/gitleaks" git --no-banner --redact --log-level error --config "$ROOT/.gitleaks.toml"
     --report-format json )

gitleaks_run() {  # extra args...
  local report="$TMP/gl.json"
  "${GL[@]}" --report-path "$report" --exit-code 0 "$@" "$ROOT" >/dev/null 2>"$TMP/gl.err"
  local rc=$?
  if [[ $rc -ne 0 ]]; then echo "gitleaks の実行に失敗した:"; sed -e 's/^/  /' "$TMP/gl.err" | head -5; return 1; fi
  python3 "$SEC/report.py" "$report"
}

check_names() {  # file names on stdin
  local bad
  bad="$(grep -E "$FORBIDDEN" | grep -vE "$ALLOWED" || true)"
  [[ -z "$bad" ]] && return 0
  printf '%s\n' "$bad" | sed -e 's/^/FORBIDDEN /'
  echo "秘密情報を含みうるファイルは追跡しない（.gitignore に追加し、git rm --cached で外す）"
  return 1
}

mode_staged() {
  need_tools
  git diff --cached --name-only --diff-filter=AMR | check_names || return 1
  gitleaks_run --pre-commit --staged
}
mode_push() {
  need_tools
  # Everything that can be sent and the remote does not have yet: the ref being pushed
  # (pre-commit sets PRE_COMMIT_TO_REF / PRE_COMMIT_REMOTE_NAME for each pushed ref),
  # plus every local branch and tag, so pushing another branch or a tag cannot slip past.
  local remote="${PRE_COMMIT_REMOTE_NAME:-origin}" to="${PRE_COMMIT_TO_REF:-}"
  git remote | grep -qx "$remote" || remote=origin
  gitleaks_run --log-opts="${to:+$to }HEAD --branches --tags --not --remotes=$remote"
}
mode_history() { need_tools; gitleaks_run --log-opts="--all"; }

mode_selftest() {
  need_tools
  local fails=0 d="$TMP/fixture"
  mkdir -p "$d" && git -C "$d" init -q
  # Dummy values generated now, never written into this repository.
  local gh_tok cx_tok
  gh_tok="ghp_$(LC_ALL=C tr -dc 'A-Za-z0-9' </dev/urandom | head -c 36)"
  cx_tok="cxufo_test_$(LC_ALL=C tr -dc 'A-Za-z0-9' </dev/urandom | head -c 32)"
  printf 'GITHUB_TOKEN = "%s"\nSERVICE_KEY = "%s"\n' "$gh_tok" "$cx_tok" > "$d/settings.py"
  git -C "$d" add settings.py && git -C "$d" -c user.name=t -c user.email=t@example.invalid commit -qm fixture

  "${GL[@]}" --report-path "$TMP/st.json" --exit-code 0 "$d" >/dev/null 2>&1
  if python3 "$SEC/report.py" "$TMP/st.json" > "$TMP/st.txt"; then
    echo "  FAIL  gitleaks: 検出しなかった"; fails=$((fails + 1))
  else
    for rule in github-pat cxufo-api-key; do
      grep -q "rule=$rule" "$TMP/st.txt" && echo "  ok    gitleaks: $rule を検出" || { echo "  FAIL  gitleaks: $rule を検出しない"; fails=$((fails + 1)); }
    done
  fi
  if grep -qF -e "$gh_tok" -e "$cx_tok" "$TMP/st.txt" "$TMP/st.json" 2>/dev/null; then
    echo "  FAIL  出力にダミーの値そのものが含まれている"; fails=$((fails + 1))
  else
    echo "  ok    出力にキーの値が含まれない（ファイル・ルール・行のみ）"
  fi
  if printf '.env\nkeys/id_ed25519\nconfig/secrets.h\n' | check_names >/dev/null; then
    echo "  FAIL  禁止ファイル名を検出しない"; fails=$((fails + 1))
  else
    echo "  ok    禁止ファイル名（.env, 秘密鍵, secrets.h）を検出"
  fi
  if printf 'config/secrets.h.example\n.env.example\nsrc/main.cpp\n' | check_names >/dev/null; then
    echo "  ok    ひな形（.example）と通常のファイルは通す"
  else
    echo "  FAIL  ひな形や通常のファイルを止めてしまう"; fails=$((fails + 1))
  fi
  [[ $fails -eq 0 ]] && echo "selftest: OK" || echo "selftest: $fails 件失敗"
  [[ $fails -eq 0 ]]
}

case "${1:-}" in
  staged|push|history|selftest) "mode_$1" ;;
  *) sed -n '2,10p' "$0"; exit 2 ;;
esac
