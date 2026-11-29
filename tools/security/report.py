#!/usr/bin/env python3
"""Summarise a gitleaks JSON report WITHOUT secret values.

  report.py <report.json>

Only file, rule, line, commit and what to do are printed. The Match / Secret
fields are never read out, so a value cannot leak into logs or PR comments.
Exit 1 when there are findings.
"""

from __future__ import annotations

import json
import sys

ADVICE = ("対処: 値をコードから取り除き、環境変数か .gitignore 済みのファイルに移す。"
          "一度でもコミット・push した値は漏えいしたものとして発行元で無効化（ローテーション）し、"
          "履歴からの削除はユーザーと相談する（force push を伴うため）。")


def main(path: str) -> int:
    try:
        with open(path) as fh:
            findings = json.load(fh)
    except (OSError, ValueError):
        print("gitleaks: レポートを読めない（%s）" % path)
        return 1
    for f in findings:
        commit = (f.get("Commit") or "")[:8] or "(未コミット)"
        print("SECRET  rule=%s  file=%s  line=%s  commit=%s"
              % (f.get("RuleID"), f.get("File"), f.get("StartLine"), commit))
    if findings:
        print("gitleaks: %d 件の秘密情報らしき値を検出（値は表示しない）。%s" % (len(findings), ADVICE))
        return 1
    print("gitleaks: 検出 0 件")
    return 0


if __name__ == "__main__":
    if len(sys.argv) != 2:
        print(__doc__)
        sys.exit(2)
    sys.exit(main(sys.argv[1]))
