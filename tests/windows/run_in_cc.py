"""The plugin DLLs in a CloudCompare for Windows, own build or official one (run by CI on Windows):

    python run_in_cc.py <CloudCompare folder> <folder with the plugin DLLs> <work folder>

1. imports: every function that a plugin takes from the DLLs shipped with CloudCompare has to be
   exported there (a missing one = Windows refuses to load the plugin),
2. start: CloudCompare on the command line has to list every plugin as found.

Works on a copy of the CloudCompare folder. Needs: pip install pefile.
Exit code 1 when anything fails.
"""
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

import pefile


def exports(path):
    pe = pefile.PE(str(path), fast_load=True, max_symbol_exports=1 << 20)  # Qt6Widgets is over the default limit
    pe.parse_data_directories([pefile.DIRECTORY_ENTRY["IMAGE_DIRECTORY_ENTRY_EXPORT"]])
    d = getattr(pe, "DIRECTORY_ENTRY_EXPORT", None)
    return {s.name for s in d.symbols if s.name} if d else set()


def imports(path):
    pe = pefile.PE(str(path), fast_load=True)
    pe.parse_data_directories([pefile.DIRECTORY_ENTRY["IMAGE_DIRECTORY_ENTRY_IMPORT"]])
    return {e.dll.decode().lower(): [i.name for i in e.imports if i.name] for e in getattr(pe, "DIRECTORY_ENTRY_IMPORT", [])}


def version(path):
    pe = pefile.PE(str(path), fast_load=True)
    pe.parse_data_directories([pefile.DIRECTORY_ENTRY["IMAGE_DIRECTORY_ENTRY_RESOURCE"]])
    f = pe.VS_FIXEDFILEINFO[0]
    return f"{f.FileVersionMS >> 16}.{f.FileVersionMS & 0xffff}.{f.FileVersionLS >> 16}"


def check_imports(cc, dlls):
    shipped = {p.name.lower(): p for p in cc.glob("*.dll")}
    system = Path(os.environ["SystemRoot"]) / "System32"
    cache, bad = {}, 0
    for dll in dlls:
        missing = []
        for name, functions in imports(dll).items():
            if name in shipped:
                if name not in cache:
                    cache[name] = exports(shipped[name])
                missing += [f"{name}: {f.decode()}" for f in functions if f not in cache[name]]
            elif not name.startswith("api-ms-") and not (system / name).exists():
                missing.append(f"{name}: the whole DLL")
        print(f"  {dll.name}: " + ("all imports found" if not missing else f"{len(missing)} MISSING"))
        for m in missing[:12]:
            print("      " + m)
        bad += bool(missing)
    return bad


def check_start(cc, dlls):
    r = subprocess.run([str(cc / "CloudCompare.exe"), "-SILENT", "-CLEAR"], capture_output=True, timeout=300)
    log = (r.stdout + r.stderr).decode("utf-8", "replace")
    bad = 0
    for dll in dlls:
        found = re.search(rf"Plugin found: .*\({re.escape(dll.name)}\)", log)
        print(f"  {dll.name}: " + ("loaded" if found else "NOT LOADED"))
        bad += not found
    if bad:
        print("\n".join("      " + l for l in log.splitlines() if "lugin" in l) or f"      no output, exit code {r.returncode}")
    return bad


def main():
    src, dll_dir, out = (Path(a).resolve() for a in sys.argv[1:4])
    out.mkdir(parents=True, exist_ok=True)
    cc = out / "cc"
    shutil.rmtree(cc, ignore_errors=True)
    shutil.copytree(src, cc)
    dlls = sorted(dll_dir.glob("*.dll"))
    print(f"Qt in CloudCompare: {version(cc / 'Qt6Core.dll')}, plugins: {len(dlls)}")
    print("Imports:")
    bad = check_imports(cc, dlls)
    for d in dlls:
        shutil.copy(d, cc / "plugins")
    print("Start:")
    bad += check_start(cc, dlls)
    shutil.rmtree(cc, ignore_errors=True)
    print("OK" if not bad and dlls else "FAILED")
    return 0 if not bad and dlls else 1


sys.exit(main())
