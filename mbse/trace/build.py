# -*- coding: utf-8 -*-
"""Build the ledger: HTML, then check it (check_trace.py) and build again so the check page is current.

    mbse/trace/.venv/Scripts/python mbse/trace/build.py      -> mbse/trace/_build/html/index.html
"""
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "_build", "html")


def sphinx():
    r = subprocess.run([sys.executable, "-m", "sphinx", "-b", "html", "-q", HERE, OUT], capture_output=True, text=True,
                       encoding="utf-8", errors="replace")
    if r.returncode:
        sys.exit(r.stdout + r.stderr)
    return r.stderr


if __name__ == "__main__":
    os.makedirs(os.path.join(HERE, "generated"), exist_ok=True)
    body = os.path.join(HERE, "generated", "check_body.md")
    for f in (body, os.path.join(HERE, "generated", "matrix_body.md")):
        if not os.path.exists(f):
            open(f, "w", encoding="utf-8").write("（まだ点検していません）\n")
    sphinx()
    import check_trace
    check_trace.main(os.path.join(OUT, "needs.json"), body)
    warn = sphinx()
    print(warn.strip() or "Sphinx の警告なし")
    print("->", os.path.join(OUT, "index.html"))
