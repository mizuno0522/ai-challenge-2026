#!/usr/bin/env python3
"""launch XML を「実際に読み込んで」検証する。

なぜ ET.parse では足りないか
----------------------------
引き継ぎの再発防止 #1 は「launch を編集したら XML 構文検証（ET.parse）を通す」
だったが、**それでは足りない**ことが 2026-08-03 に実測で分かった。

    <param name="slack_base_weight" value="$(env SLACK_W 0.0)" type="double"/>

これは XML としては完全に正当なので ET.parse を通る。しかし launch の型識別子に
`double` は存在せず（正しくは `float`）、起動時に

    ValueError: Got invalid type identifier 'double'

で **launch 全体が読み込みに失敗し、車が1台も動かなかった**。ET.parse が拾えるのは
タグの閉じ忘れだけで、`$(...)` の置換名・型識別子・属性名の誤りは一切拾えない。

このスクリプトは launch のフロントエンドで LaunchDescription まで構築するので、
その層の誤りを起動前に落とせる。`$(env ...)` などの置換は遅延評価なので、
環境変数が無くてもここでは解決されない（＝既定値の有無はここでは分からない。
それは別途 grep で見ること）。

使い方（ROS 環境が要るのでコンテナ内で走らせる）:
    docker compose run --rm --no-deps -T autoware-command \
        python3 /aichallenge/utils/validate_launch.py
    # 自己テスト（壊したコピーを本当に検出できるか）も併せて行う
    ... validate_launch.py --self-test
"""

import argparse
import glob
import os
import sys
import tempfile

LAUNCH_GLOBS = [
    "/aichallenge/workspace/src/aichallenge_submit/**/launch/**/*.xml",
]


def check(path: str) -> str | None:
    """読み込めれば None、駄目ならエラー文字列を返す。"""
    from launch.frontend import Parser
    try:
        with open(path, "r", encoding="utf-8") as f:
            root_entity, parser = Parser.load(f)
            parser.parse_description(root_entity)
    except Exception as ex:  # noqa: BLE001 - 何であれ起動前に知りたい
        return f"{type(ex).__name__}: {ex}"
    return None


def collect() -> list:
    files = []
    for g in LAUNCH_GLOBS:
        files += glob.glob(g, recursive=True)
    return sorted(set(files))


def self_test() -> bool:
    """壊したコピーを本当に検出できるかを確かめる。

    検出できない検証は、無いより悪い（通ったことを根拠にしてしまうため）。
    """
    body = ('<launch>\n'
            '  <node pkg="demo_nodes_cpp" exec="talker">\n'
            '    <param name="x" value="1.0" type="{t}"/>\n'
            '  </node>\n'
            '</launch>\n')
    ok = True
    with tempfile.TemporaryDirectory() as d:
        good = os.path.join(d, "good.launch.xml")
        bad = os.path.join(d, "bad.launch.xml")
        open(good, "w").write(body.format(t="float"))
        open(bad, "w").write(body.format(t="double"))
        if check(good) is not None:
            print(f"自己テスト NG: 正当な launch を落とした -> {check(good)}")
            ok = False
        if check(bad) is None:
            print("自己テスト NG: type='double' を検出できていない")
            ok = False
    print("自己テスト:", "OK（壊れた launch を検出できる）" if ok else "NG")
    return ok


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--self-test", action="store_true")
    ap.add_argument("paths", nargs="*")
    args = ap.parse_args()

    rc = 0
    if args.self_test and not self_test():
        rc = 1

    files = args.paths or collect()
    bad = 0
    for f in files:
        err = check(f)
        if err:
            print(f"NG  {f}\n    {err}")
            bad += 1
    print(f"launch 読み込み検証: {len(files)} ファイル中 {bad} 件 NG")
    return 1 if (bad or rc) else 0


if __name__ == "__main__":
    sys.exit(main())
