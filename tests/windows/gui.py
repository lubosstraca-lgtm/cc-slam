"""The plugin DLLs in a CloudCompare for Windows, own build or official one (run by CI on Windows):

    python run_in_cc.py <CloudCompare folder> <folder with the plugin DLLs> <out folder> [--gui]

1. imports: every function that a plugin takes from the DLLs shipped with CloudCompare has to be
   exported there (a missing one = Windows refuses to load the plugin),
2. start: CloudCompare on the command line has to list every plugin as found,
3. --gui: CloudCompare starts with its windows (software OpenGL) and the X-ray plugin exports its
   synthetic scene (see tests/gui/xray_export.sh); a screenshot goes to the out folder.

Works on a copy of the CloudCompare folder. Needs: pip install pefile pillow.
Exit code 1 when anything fails.
"""
import os
import re
import shutil
import subprocess
import sys
import time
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


def shot_b64(f):
    import base64, io
    from PIL import Image
    i = Image.open(f).convert("RGB"); i.thumbnail((1000, 800)); b = io.BytesIO(); i.save(b, "JPEG", quality=45)
    t = base64.b64encode(b.getvalue()).decode()
    print("JPG " + f.stem); [print(t[k:k + 4000]) for k in range(0, len(t), 4000)]; print("END " + f.stem, flush=True)


def check_gui(cc, out):
    from PIL import ImageGrab

    png = out / "xray-export.png"
    env = dict(os.environ, SLAMKIT_XRAY_TEST_RUN="1", SLAMKIT_XRAY_TEST_SYNTH="1",
               SLAMKIT_XRAY_TEST_WAIT="20000", SLAMKIT_XRAY_TEST=f"2;0.05;1;{png}")
    log = open(out / "gui.txt", "wb")
    p = subprocess.Popen([str(cc / "CloudCompare.exe")], env=env, stdout=log, stderr=subprocess.STDOUT)
    end = time.time() + 240
    shot = 0
    while p.poll() is None and time.time() < end:
        time.sleep(12)
        if shot < 8:
            ImageGrab.grab().save(out / f"screen-{shot}.png"); shot_b64(out / f"screen-{shot}.png")
            shot += 1
    if p.poll() is None:
        p.kill()
        print("  did not finish in 7 minutes")
        return 1
    log.close()
    print((out / "gui.txt").read_text("utf-8", "replace"))
    if png.exists():
        shot_b64(png)
    ok = p.returncode == 0 and png.exists()
    print(f"  exit code {p.returncode & 0xffffffff:#x}, exported image: {'yes' if png.exists() else 'NO'}")
    return not ok


def main():
    src, dll_dir, out = (Path(a).resolve() for a in sys.argv[1:4])
    out.mkdir(parents=True, exist_ok=True)
    cc = out / "cc"
    shutil.rmtree(cc, ignore_errors=True)
    shutil.copytree(src, cc)
    dlls = sorted(dll_dir.glob("*.dll"))
    print(f"Qt in CloudCompare: {version(cc / 'Qt6Core.dll')}, plugins: {len(dlls)}")
    print("Imports:")
    bad = 0
    for d in dlls:
        shutil.copy(d, cc / "plugins")
    print("Start:")

    if "--gui" in sys.argv:
        soft = cc / "opengl32sw.dll"
        qt = Path(os.environ.get("QT_ROOT_DIR", "")) / "bin" / "opengl32sw.dll"
        print("sw in package", soft.exists(), "sw in Qt", qt.exists())
        if not soft.exists() and qt.exists():
            shutil.copy(qt, soft)
        if os.environ.get("AS_SYSTEM_GL") and soft.exists():
            shutil.copy(soft, cc / "opengl32.dll")
        print("Windows:")
        bad += check_gui(cc, out)
    shutil.rmtree(cc, ignore_errors=True)
    print("OK" if not bad and dlls else "FAILED")
    return 0 if not bad and dlls else 1


sys.exit(main())
