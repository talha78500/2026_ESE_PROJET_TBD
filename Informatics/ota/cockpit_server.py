"""Serveur local du cockpit robot TBD.

    python cockpit_server.py            -> http://127.0.0.1:8090/cockpit.html

Sert les pages du dossier ota/ et ajoute 4 actions que le navigateur ne peut pas faire seul :
    GET  /api/status             outils trouves + pour chaque firmware : taille Flash/RAM, date
    GET  /api/firmware?v=ia      le .bin compile (pour le flash Bluetooth)
    POST /api/build  {"variant"} compile le firmware "ia" (build/Release) ou "sans_ia" (build/Release-sansIA)
    POST /api/flash  {"variant"} flashe ce firmware par la sonde ST-Link (USB), adresse 0x08004000

Deux firmwares pour comparer : "ia" (option CMake TBD_AVEC_IA=ON) et "sans_ia" (TBD_AVEC_IA=OFF).

Securite : n'ecoute que sur 127.0.0.1, n'execute que ces commandes fixes (aucun argument venant
de la page), et exige l'en-tete X-Cockpit sur les POST : une autre page web ne peut pas les declencher.
"""
import glob
import http.server
import json
import os
import socketserver
import subprocess
import sys
import threading

PORT = 8090
ICI = os.path.dirname(os.path.abspath(__file__))
INFORMATICS = os.path.normpath(os.path.join(ICI, ".."))
VARIANTES = {
    "ia":      {"dir": os.path.join(INFORMATICS, "build", "Release"),        "avec_ia": "ON"},
    "sans_ia": {"dir": os.path.join(INFORMATICS, "build", "Release-sansIA"), "avec_ia": "OFF"},
}
APP_ADDR = "0x08004000"
FLASH_MAX = 112 * 1024        # region FLASH de l'application (STM32G431xx_FLASH.ld)
RAM_MAX = 32752               # region RAM (32 Ko moins la mailbox OTA)


def _bin(v):
    return os.path.join(VARIANTES[v]["dir"], "Informatics.bin")


def _elf(v):
    return os.path.join(VARIANTES[v]["dir"], "Informatics.elf")

_verrou = threading.Lock()   # une seule compilation / un seul flash a la fois


def _premier(motifs):
    for m in motifs:
        trouves = sorted(glob.glob(m))
        if trouves:
            return trouves[-1]
    return None


def outils():
    st = r"C:\ST\STM32CubeIDE_*\STM32CubeIDE\plugins"
    prog = _premier([
        st + r"\*cubeprogrammer*\tools\bin\STM32_Programmer_CLI.exe",
        r"C:\Program Files\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe",
    ])
    cmake = _premier([st + r"\*externaltools.cmake*\tools\bin\cmake.exe"])
    ninja = _premier([st + r"\*externaltools.ninja*\tools\bin\ninja.exe"])
    gcc = _premier([st + r"\*gnu-tools-for-stm32*\tools\bin\arm-none-eabi-gcc.exe"])
    return {"programmer": prog, "cmake": cmake, "ninja": ninja, "gcc": gcc}


def _env_outils(o):
    env = dict(os.environ)
    dossiers = [os.path.dirname(o[k]) for k in ("cmake", "ninja", "gcc") if o[k]]
    env["PATH"] = os.pathsep.join(dossiers + [env.get("PATH", "")])
    return env


def memoire(v, o=None):
    """Flash = text + data, RAM statique = data + bss (inclut le tas FreeRTOS)."""
    o = o or outils()
    elf = _elf(v)
    if not (o["gcc"] and os.path.isfile(elf)):
        return None
    size = os.path.join(os.path.dirname(o["gcc"]), "arm-none-eabi-size.exe")
    try:
        p = subprocess.run([size, elf], capture_output=True, text=True, timeout=20,
                           creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
        text, data, bss = (int(x) for x in p.stdout.splitlines()[1].split()[:3])
    except Exception:
        return None
    return {"flash": text + data, "flash_max": FLASH_MAX, "ram": data + bss, "ram_max": RAM_MAX,
            "text": text, "data": data, "bss": bss}


def _lancer(cmd, env=None, timeout=600):
    p = subprocess.run(cmd, cwd=INFORMATICS, env=env, capture_output=True, text=True,
                       errors="replace", timeout=timeout,
                       creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
    log = (p.stdout or "") + (p.stderr or "")
    return p.returncode, log


def compiler(v):
    o = outils()
    if not o["cmake"]:
        return False, "cmake de STM32CubeIDE introuvable."
    env = _env_outils(o)
    d = VARIANTES[v]["dir"]
    log = ""
    if not os.path.isfile(os.path.join(d, "build.ninja")):
        code, log = _lancer([o["cmake"], "-S", INFORMATICS, "-B", d, "-G", "Ninja",
                             "-DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake",
                             "-DCMAKE_BUILD_TYPE=Release", "-DTBD_AVEC_IA=" + VARIANTES[v]["avec_ia"]], env)
        if code != 0:
            return False, log
    code, log2 = _lancer([o["cmake"], "--build", d, "--target", "Informatics"], env)
    return code == 0, log + log2


def flasher(v):
    o = outils()
    if not o["programmer"]:
        return False, "STM32_Programmer_CLI introuvable (STM32CubeIDE ou STM32CubeProgrammer)."
    if not os.path.isfile(_bin(v)):
        return False, "Ce firmware n'est pas encore compile : lance d'abord la compilation."
    code, log = _lancer([o["programmer"], "-c", "port=SWD", "mode=UR", "-w", _bin(v), APP_ADDR, "-v", "-rst"],
                        timeout=180)
    ok = code == 0 and "verified successfully" in log.lower()
    if "voltage" in log.lower() and "0.0" in log and not ok:
        log += "\n-> La sonde ne voit pas la carte : robot allume ? cable ST-Link bien enfonce ?"
    return ok, log


def statut():
    o = outils()
    info = {"tools": {k: bool(x) for k, x in o.items()}, "variants": {}}
    for v in VARIANTES:
        b = _bin(v)
        e = {"built": os.path.isfile(b)}
        if e["built"]:
            st = os.stat(b)
            e.update(size=st.st_size, mtime=st.st_mtime, mem=memoire(v, o))
        info["variants"][v] = e
    return info


class Handler(http.server.SimpleHTTPRequestHandler):
    def __init__(self, *a, **k):
        super().__init__(*a, directory=ICI, **k)

    def log_message(self, fmt, *args):
        if "/api/" in (args[0] if args else ""):
            sys.stderr.write("[cockpit] " + (fmt % args) + "\n")

    def _json(self, code, obj):
        data = json.dumps(obj).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def end_headers(self):
        if not self.path.startswith("/api/"):
            self.send_header("Cache-Control", "no-store")
        super().end_headers()

    def do_GET(self):
        if self.path == "/api/status":
            return self._json(200, statut())
        if self.path.startswith("/api/firmware"):
            v = "sans_ia" if self.path.endswith("v=sans_ia") else "ia"
            if not os.path.isfile(_bin(v)):
                return self._json(404, {"error": "Firmware non compile."})
            with open(_bin(v), "rb") as f:
                data = f.read()
            self.send_response(200)
            self.send_header("Content-Type", "application/octet-stream")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
            return
        if self.path in ("/", ""):
            self.path = "/cockpit.html"
        return super().do_GET()

    def do_POST(self):
        if self.headers.get("X-Cockpit") != "1":
            return self._json(403, {"ok": False, "log": "Requete refusee."})
        actions = {"/api/build": compiler, "/api/flash": flasher}
        f = actions.get(self.path)
        if not f:
            return self._json(404, {"ok": False, "log": "Action inconnue."})
        try:
            n = int(self.headers.get("Content-Length") or 0)
            corps = json.loads(self.rfile.read(n) or b"{}") if n else {}
        except Exception:
            corps = {}
        v = corps.get("variant", "ia")
        if v not in VARIANTES:
            return self._json(400, {"ok": False, "log": "Firmware inconnu."})
        if not _verrou.acquire(blocking=False):
            return self._json(409, {"ok": False, "log": "Une compilation ou un flash est deja en cours."})
        try:
            ok, log = f(v)
        except subprocess.TimeoutExpired:
            ok, log = False, "Temps depasse."
        finally:
            _verrou.release()
        return self._json(200, {"ok": ok, "log": log[-6000:], **statut()})


class Serveur(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


if __name__ == "__main__":
    srv = Serveur(("127.0.0.1", PORT), Handler)
    print(f"Cockpit : http://127.0.0.1:{PORT}/cockpit.html  (Ctrl+C pour arreter)")
    o = outils()
    print("Outils :", ", ".join(f"{k}={'ok' if v else 'ABSENT'}" for k, v in o.items()))
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
