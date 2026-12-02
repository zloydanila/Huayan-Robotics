r"""Фрезеровка, шаг 2: прочитать G-code и показать траекторию в 3D -- без робота.

Пишет в консоль итог (длина резания, время, габариты, ошибки и предупреждения по строкам) и делает страницу
data/milling/preview_<имя>.html -- открыть в браузере: синее -- рабочие ходы, красный пунктир -- холостые,
оси в нуле программы (X красная, Y зелёная, Z синяя), серая рамка -- габарит.

Запуск из корня репо:
    .\.venv\Scripts\python.exe experiments\milling\gcode_preview.py experiments\milling\samples\square_circle.nc
    .\.venv\Scripts\python.exe experiments\milling\gcode_preview.py моя_деталь.nc --open
"""
import argparse
import html
import json
import os
import webbrowser

from rawshan.core.paths import DATA_DIR, REPO
from rawshan.processes.milling import gcode as G

STATIC = os.path.join(REPO, "apps", "web", "static")
PAGE = """<!DOCTYPE html><html lang="ru"><head><meta charset="utf-8"><title>G-code: {name}</title>
<style>body{{font:14px/1.45 system-ui,sans-serif;margin:16px;color:#222}}#v{{border:1px solid #ccc;border-radius:6px}}
.err{{color:#c0262d}}.warn{{color:#a86400}}td{{padding:2px 10px 2px 0}}code{{background:#f2f2f2;padding:0 3px}}</style></head>
<body><h2>{name}</h2>
<table>{rows}</table>
<p><label><input type="checkbox" id="rap" checked> холостые ходы</label>
 &nbsp; строка: <input id="ln" type="number" min="1" style="width:6em"> (подсветить)
 &nbsp; <button id="rs">вид по умолчанию</button></p>
<div id="v"></div>
{problems}
<script src="{three}"></script><script src="{orbit}"></script><script src="{viewer}"></script>
<script>var data={data};var v=RawshanGcode3D.mount(document.getElementById("v"),data,{{height:560}});
document.getElementById("rap").onchange=function(e){{v.showRapids(e.target.checked)}};
document.getElementById("ln").oninput=function(e){{v.highlightLine(+e.target.value)}};
document.getElementById("rs").onclick=function(){{v.resetView()}};</script></body></html>"""


def fmt_time(s):
    return f"{int(s // 60)}:{int(s % 60):02d}"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("file")
    ap.add_argument("--rapid", type=float, default=50.0, help="скорость холостых ходов руки, мм/с (для оценки времени)")
    ap.add_argument("--tol", type=float, default=0.01, help="точность разбиения дуг, мм")
    ap.add_argument("--open", action="store_true", help="сразу открыть в браузере")
    a = ap.parse_args()
    with open(a.file, encoding="utf-8", errors="replace") as f:
        prog = G.parse(f.read(), arc_tol_mm=a.tol)
    st = prog.stats(a.rapid)
    name = os.path.basename(a.file)
    b = prog.bounds("cut") or prog.bounds()
    print(f"{name}: строк {prog.lines}, перемещений {st['moves']}, отрезков {st['segments']}")
    print(f"  резание {st['cut_mm']} мм, холостые {st['rapid_mm']} мм, время ≈ {fmt_time(st['time_s'])} "
          f"(холостые {a.rapid:g} мм/с)")
    if b:
        print("  габарит резания: X {:.2f}..{:.2f}  Y {:.2f}..{:.2f}  Z {:.2f}..{:.2f} мм".format(
            b[0][0], b[1][0], b[0][1], b[1][1], b[0][2], b[1][2]))
    for ln, t in prog.errors:
        print(f"  ОШИБКА, строка {ln}: {t}")
    for ln, t in prog.warnings:
        print(f"  предупреждение, строка {ln}: {t}")
    print("  программа", "годится" if prog.ok else "НЕ ГОДИТСЯ к запуску -- исправьте ошибки")

    d = G.preview_data(prog, rapid_mm_s=a.rapid)
    rows = [("строк / перемещений / отрезков", f"{prog.lines} / {st['moves']} / {st['segments']}"),
            ("резание / холостые", f"{st['cut_mm']} / {st['rapid_mm']} мм"),
            ("время ≈", f"{fmt_time(st['time_s'])} (холостые {a.rapid:g} мм/с)")]
    if b:
        rows.append(("габарит резания", "X {:.1f}..{:.1f}, Y {:.1f}..{:.1f}, Z {:.2f}..{:.2f} мм".format(
            b[0][0], b[1][0], b[0][1], b[1][1], b[0][2], b[1][2])))
    rows.append(("итог", "годится" if prog.ok else "<b class=err>НЕ ГОДИТСЯ к запуску</b>"))
    probs = "".join(f"<div class=err>строка {ln}: {html.escape(t)}</div>" for ln, t in prog.errors) + \
        "".join(f"<div class=warn>строка {ln}: {html.escape(t)}</div>" for ln, t in prog.warnings)
    out_dir = os.path.join(DATA_DIR, "milling")
    os.makedirs(out_dir, exist_ok=True)
    out = os.path.join(out_dir, f"preview_{os.path.splitext(name)[0]}.html")
    rel = lambda p: os.path.relpath(p, out_dir).replace(os.sep, "/")
    with open(out, "w", encoding="utf-8") as f:
        f.write(PAGE.format(name=html.escape(name), data=json.dumps(d), problems=probs,
                            rows="".join(f"<tr><td>{k}</td><td>{v}</td></tr>" for k, v in rows),
                            three=rel(os.path.join(STATIC, "vendor", "three", "three.min.js")),
                            orbit=rel(os.path.join(STATIC, "vendor", "three", "OrbitControls.js")),
                            viewer=rel(os.path.join(STATIC, "gcode3d.js"))))
    print("  просмотр:", os.path.relpath(out, REPO))
    if a.open:
        webbrowser.open("file://" + os.path.abspath(out))


if __name__ == "__main__":
    main()
