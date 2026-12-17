"""Bundle the mill's material viewer for offline use. No controller, no camera."""
import argparse
import hashlib
import json
import re
from pathlib import Path

from rawshan.processes.milling import programs as P, servo

ROOT = Path(__file__).resolve().parents[2]
STATIC = ROOT / "apps/mill/static"
THREE = ROOT / "apps/web/static/vendor/three"
LICENSE = """Copyright 2010-2022 Three.js Authors

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE."""


def page(source: Path, state: Path | None = None, ucs_zero=False, *, period_ms=None, lift_mm=0.) -> str:
    if source.stat().st_size > P.MAX_BYTES:
        raise P.ProgramError("Программа слишком велика для просмотра")
    text = source.read_text(encoding="utf-8-sig")
    snapshot = json.loads(state.read_text(encoding="utf-8-sig")) if state else {}
    data = P.material_program(source.name, text, hashlib.sha256(text.encode()).hexdigest(),
                              snapshot.get("machine", snapshot), archive=bool(state), ucs_zero=ucs_zero,
                              period_ms=period_ms, lift_mm=lift_mm, review=True)
    payload = json.dumps(data, ensure_ascii=False, allow_nan=False, separators=(",", ":")).replace("<", "\\u003c")
    html = (STATIC / "material.html").read_text(encoding="utf-8")
    css = (STATIC / "material.css").read_text(encoding="utf-8")
    html = re.sub(r'<link rel="stylesheet" [^>]+>', lambda _: f"<style>{css}</style>", html)

    def inline(match):
        name = Path(match.group(1).partition("?")[0]).name
        folder = THREE if name in ("three.min.js", "OrbitControls.js") else STATIC
        script = (folder / name).read_text(encoding="utf-8")
        return f"<script>\n{script}\n</script>"

    html = re.sub(r'<script src="([^"]+)"></script>', inline, html)
    worker = (STATIC / "material-surface.js").read_text(encoding="utf-8") + "\n" + (
        STATIC / "material-worker.js").read_text(encoding="utf-8")
    clearance = "\n".join((STATIC / name).read_text(encoding="utf-8") for name in
                          ("material-surface.js", "material-arm.js", "material-clearance.js"))
    return html.replace("</head>", f"""<!-- {LICENSE} -->
<script id="program-data" type="application/json">{payload}</script>
<script id="clearance-source" type="text/plain">{clearance}</script>
<script id="worker-source" type="text/plain">{worker}</script>
</head>""")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--state", type=Path, help="Снимок /mill/api/state или его поле machine")
    parser.add_argument("--period-ms", type=int, choices=servo.PERIODS_MS, help="Период плана ServoEsJ")
    parser.add_argument("--ucs-zero", action="store_true", help="Сравнить с нулём в точке 1 для быстрого режима")
    args = parser.parse_args()
    if args.output.suffix.lower() != ".html" or args.source.resolve() == args.output.resolve():
        parser.error("Укажите отдельный выходной файл .html")
    if args.state and args.state.resolve() == args.output.resolve():
        parser.error("Нельзя заменять снимок установки")
    args.output.write_text(page(args.source, args.state, args.ucs_zero, period_ms=args.period_ms), encoding="utf-8")
    print(args.output)


if __name__ == "__main__":
    main()
