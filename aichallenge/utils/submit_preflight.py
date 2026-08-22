#!/usr/bin/env python3
"""提出前の必須チェック。**ローカル検証をすり抜ける環境差**を静的に検出する。

なぜ作ったか（2026-08-22・実害あり）
------------------------------------
MPPI をリリースしたが**クラウドで車が1mmも動かず敗退**した。原因:

    launch  `$(env CONTROL_STACK mppi)`                    → 既定 **mppi**
    ノード  `os.environ.get("CONTROL_STACK", "mpc")`       → 既定 **mpc**   ← 不一致

env が無い環境（クラウド）ではノード側の既定が効き、`_sole_controller=False` になって
指令が `/control/command/control_cmd_mppi` へ出る。CONTROL_STACK=mppi の構成では
control_selector を起動しないので**誰も購読しておらず、車は動かない**。

⚠️ **ローカルの eval では絶対に再現しない。** docker-compose の `autoware-base` が
`CONTROL_STACK=${CONTROL_STACK:-mppi}` を注入するため、eval は常に env 付きで走る。
一方クラウドは compose を使わないので env が無い。＝ **検証環境と本番環境が違う**。

このスクリプトは同種の不一致を**名前ごとに突き合わせて**検出する。

チェック内容
------------
  1. launch の `$(env NAME default)` と ノードの `os.environ.get("NAME", default)` の**既定が一致するか**
  2. compose に登録がある env は、その既定も一致するか（**警告**。compose は提出物に入らない）
  3. 提出 tar に compose が入っていないこと（入っていないのが正しい）の再確認

使い方:
    python3 aichallenge/utils/submit_preflight.py            # 作業ツリーを検査
    python3 aichallenge/utils/submit_preflight.py --tar submit/aichallenge_submit.tar.gz
戻り値: 不一致があれば **1**（CI/手順で止められるように）
"""
import argparse
import os
import re
import sys
import tarfile

SUBMIT = "aichallenge/workspace/src/aichallenge_submit"
RE_LAUNCH = re.compile(r"\$\(env\s+([A-Z][A-Z0-9_]*)\s+([^)\s]*)\s*\)")
RE_NODE = re.compile(r"environ\.get\(\s*[\"']([A-Z][A-Z0-9_]*)[\"']\s*,\s*[\"']([^\"']*)[\"']")
RE_COMPOSE = re.compile(r"\$\{([A-Z][A-Z0-9_]*):-([^}]*)\}")


def scan_tree(root):
    launch, node = {}, {}
    for dp, _dn, fn in os.walk(root):
        if "/build/" in dp or "/install/" in dp or "BehaviorTree.CPP" in dp:
            continue
        for f in fn:
            p = os.path.join(dp, f)
            try:
                s = open(p, errors="ignore").read()
            except Exception:
                continue
            if f.endswith((".xml", ".launch", ".py")) and "$(env" in s:
                for n, d in RE_LAUNCH.findall(s):
                    launch.setdefault(n, set()).add(d.strip("'\""))
            if f.endswith(".py"):
                for n, d in RE_NODE.findall(s):
                    node.setdefault(n, set()).add(d)
    return launch, node


def norm(v):
    """比較用に正規化。数値は float、真偽/文字列は小文字。"""
    v = v.strip().strip("'\"")
    try:
        return f"{float(v):.9g}"
    except ValueError:
        return v.lower()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tar")
    a = ap.parse_args()

    root = SUBMIT
    if a.tar:
        import tempfile
        root = tempfile.mkdtemp()
        with tarfile.open(a.tar) as t:
            t.extractall(root)
        names = t.getnames() if False else None
        with tarfile.open(a.tar) as t:
            if any("docker-compose" in n for n in t.getnames()):
                print("❌ 提出 tar に docker-compose が入っている（本番では使われない）")
                return 1

    launch, node = scan_tree(root)
    # ⚠️ **`environment:` ブロックだけを見る**（ピアの指摘・2026-08-22）。
    # `command:` / `volumes:` / `entrypoint:` の `${VAR:-}` は**ホスト側のシェル置換**で、
    # コンテナの環境変数とは別機構。混ぜると偽陽性が出る（実際 VEHICLE_ID が出ていた。
    # あれは zenoh の command 内で、autoware コンテナの environment には無い）。
    # ⚠️ 偽陽性が混ざると「毎回出るもの」として読み飛ばされ、**本物を見逃す**。
    compose = {}
    if os.path.exists("docker-compose.yml"):
        src = open("docker-compose.yml").read().splitlines()
        in_env = False
        base_indent = 0
        for line in src:
            st = line.strip()
            if re.match(r"^environment:\s*$", st):
                in_env = True
                base_indent = len(line) - len(line.lstrip())
                continue
            if in_env:
                ind = len(line) - len(line.lstrip())
                if st and not st.startswith("#") and ind <= base_indent:
                    in_env = False
                else:
                    for n, d in RE_COMPOSE.findall(line):
                        compose.setdefault(n, set()).add(d)

    bad, warn = [], []
    for name in sorted(set(launch) & set(node)):
        lv = {norm(x) for x in launch[name]}
        nv = {norm(x) for x in node[name]}
        if lv != nv:
            bad.append((name, sorted(launch[name]), sorted(node[name])))
    for name in sorted(set(node) | set(launch)):
        if name in compose:
            cv = {norm(x) for x in compose[name]}
            ref = {norm(x) for x in (node.get(name) or launch.get(name) or [])}
            if ref and cv != ref:
                warn.append((name, sorted(compose[name]), sorted(ref)))

    print(f"  launch の $(env ...) : {len(launch)}件 / ノードの environ.get : {len(node)}件"
          f" / 両方に出る名前 : {len(set(launch) & set(node))}件")
    for name, lv, nv in bad:
        print(f"\n❌ **既定が不一致**: {name}")
        print(f"     launch = {lv}")
        print(f"     ノード = {nv}")
        print(f"     ⚠️ env の無い環境（クラウド）では**ノード側**が効く。"
              f"ローカル eval は compose が env を注入するので**再現しない**。")
    for name, cv, rv in warn:
        print(f"\n⚠️ compose の既定がコードと違う: {name}  compose={cv} / コード={rv}")
        print(f"     compose は提出物に入らないので本番では効かない。ローカルだけ挙動が変わる。")
    if not bad:
        print("\n✅ launch とノードの env 既定は全て一致")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
