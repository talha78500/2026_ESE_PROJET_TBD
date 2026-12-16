@echo off
rem Lance le cockpit robot TBD : serveur local (compilation + flash USB en un clic) et ouvre la page.
cd /d "%~dp0"
set "PY_CMD="
where python >nul 2>nul && set "PY_CMD=python"
if not defined PY_CMD ( where py >nul 2>nul && set "PY_CMD=py -3" )
if not defined PY_CMD (
    echo Python introuvable : installe Python 3 pour lancer le cockpit.
    pause
    exit /b 1
)
start "" "http://127.0.0.1:8090/cockpit.html"
%PY_CMD% cockpit_server.py
