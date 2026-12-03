@echo off
setlocal
cd /d "%~dp0"

set "PY_CMD="
where python >nul 2>nul && set "PY_CMD=python"
if not defined PY_CMD (
    where py >nul 2>nul && set "PY_CMD=py -3"
)
if not defined PY_CMD (
    echo Erreur : Python introuvable. Lancez un serveur HTTP local sur ce dossier puis ouvrez robot_gui.html.
    pause
    exit /b 1
)

echo Ouverture de la GUI robot sur http://127.0.0.1:8091/robot_gui.html ...
start "" "http://127.0.0.1:8091/robot_gui.html"
%PY_CMD% -m http.server 8091 --bind 127.0.0.1
