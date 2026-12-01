"""Architecture rules of the rawshan package (see rawshan/__init__.py), checked on the source (~0.5 s).

  * a layer imports only layers BELOW it:  core < hw < calib < scan < motion < processes < station;
  * one process never imports another (plaster knows nothing of paint and back); processes/base.py and
    processes/registry.py are shared, not a process;
  * the station knows processes ONLY through processes/base.py and processes/registry.py -- never a
    process's own modules (a new process must not need a change in the station);
  * nothing in the package imports apps/ or experiments/ (bench programs may use the package, not back);
  * no sys.path tricks inside the package (only rawshan/hw/arm puts the vendor Elfin SDK on it).
"""
import ast
import os
import unittest

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PKG = os.path.join(REPO, "rawshan")

RANK = {"core": 0, "hw": 1, "calib": 2, "scan": 3, "motion": 4, "processes": 5, "station": 6}
PROCESS_PACKAGES = {d for d in os.listdir(os.path.join(PKG, "processes"))
                    if os.path.isdir(os.path.join(PKG, "processes", d)) and d != "__pycache__"}
STATION_MAY_USE = {"rawshan.processes", "rawshan.processes.base", "rawshan.processes.registry"}
EXPERIMENTS = {os.path.splitext(f)[0] for d, _, fs in os.walk(os.path.join(REPO, "experiments"))
               for f in fs if f.endswith(".py")}
SYS_PATH_ALLOWED = {os.path.join("rawshan", "hw", "arm", "__init__.py")}


def _sources():
    for d, _, fs in os.walk(PKG):
        for f in fs:
            if f.endswith(".py"):
                p = os.path.join(d, f)
                with open(p, encoding="utf-8") as fh:
                    yield os.path.relpath(p, REPO), ast.parse(fh.read())


def _imports(tree):
    """(line, imported module) for every absolute import in the file, nested ones too."""
    for n in ast.walk(tree):
        if isinstance(n, ast.ImportFrom) and n.level == 0 and n.module:
            yield n.lineno, n.module
            for a in n.names:       # `from rawshan.calib import to_base` imports rawshan.calib.to_base
                yield n.lineno, f"{n.module}.{a.name}"
        elif isinstance(n, ast.Import):
            for a in n.names:
                yield n.lineno, a.name


def _layer(parts):
    """('rawshan','processes','plaster',...) -> ('processes', 'plaster'); ('rawshan','scan',..) -> ('scan', None)."""
    if len(parts) < 2 or parts[0] != "rawshan" or parts[1] not in RANK:
        return None
    proc = parts[2] if parts[1] == "processes" and len(parts) > 2 and parts[2] in PROCESS_PACKAGES else None
    return parts[1], proc


class TestLayers(unittest.TestCase):
    def test_imports_go_down(self):
        bad = []
        for rel, tree in _sources():
            me = _layer(rel[:-3].split(os.sep))
            if me is None:
                continue
            for line, mod in _imports(tree):
                tgt = _layer(mod.split("."))
                if tgt is None or tgt[0] == me[0]:
                    if tgt and me[0] == "processes" and me[1] and tgt[1] and tgt[1] != me[1]:
                        bad.append(f"{rel}:{line} process {me[1]} imports process {tgt[1]} ({mod})")
                    continue
                if RANK[tgt[0]] >= RANK[me[0]]:
                    bad.append(f"{rel}:{line} {me[0]} imports {tgt[0]} ({mod})")
        self.assertEqual(bad, [], "imports against the layer order:\n" + "\n".join(bad))

    def test_station_knows_processes_only_through_the_registry(self):
        bad = []
        for rel, tree in _sources():
            if not rel.startswith(os.path.join("rawshan", "station")):
                continue
            for line, mod in _imports(tree):
                if mod.startswith("rawshan.processes") and mod not in STATION_MAY_USE:
                    bad.append(f"{rel}:{line} imports {mod}")
        self.assertEqual(bad, [], "the station uses a process directly (go through base / registry):\n"
                         + "\n".join(bad))

    def test_every_process_is_registered(self):
        from rawshan.processes import registry
        self.assertEqual(sorted(registry.names()), sorted(PROCESS_PACKAGES))

    def test_no_apps_or_experiments(self):
        bad = []
        for rel, tree in _sources():
            for line, mod in _imports(tree):
                top = mod.split(".")[0]
                if top in ("apps", "experiments") or top in EXPERIMENTS:
                    bad.append(f"{rel}:{line} imports {mod}")
        self.assertEqual(bad, [], "the package must not depend on apps/experiments:\n" + "\n".join(bad))

    def test_no_old_layout_imports(self):
        """`import elfin_arm` / `from fill_plan import ...` (modules/ before 2026-12-02, by bare name) -- in the
        package, the web app and the tests. Code written the old way (or merged from an old branch) fails here,
        not on the robot."""
        pkg_modules = {os.path.splitext(f)[0] for d, _, fs in os.walk(PKG) for f in fs
                       if f.endswith(".py") and f != "__init__.py"}
        bad = []
        for top in ("rawshan", "apps", "tests"):
            for d, _, fs in os.walk(os.path.join(REPO, top)):
                for f in fs:
                    if not f.endswith(".py"):
                        continue
                    p = os.path.join(d, f)
                    with open(p, encoding="utf-8") as fh:
                        tree = ast.parse(fh.read())
                    for line, mod in _imports(tree):
                        if mod.split(".")[0] in pkg_modules:
                            bad.append(f"{os.path.relpath(p, REPO)}:{line} imports {mod} (use rawshan.<layer>.{mod})")
        self.assertEqual(bad, [], "old-layout imports:\n" + "\n".join(bad))

    def test_no_sys_path_tricks(self):
        bad = []
        for rel, tree in _sources():
            if rel in SYS_PATH_ALLOWED:
                continue
            for n in ast.walk(tree):
                if (isinstance(n, ast.Attribute) and n.attr == "path" and isinstance(n.value, ast.Name)
                        and n.value.id == "sys"):
                    bad.append(f"{rel}:{n.lineno}")
        self.assertEqual(bad, [], "sys.path used inside the package (import by package path instead):\n"
                         + "\n".join(bad))


if __name__ == "__main__":
    unittest.main()
