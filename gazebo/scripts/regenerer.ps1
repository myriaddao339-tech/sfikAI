# Sfika 7" : regenere tout le modele Gazebo depuis le modele FreeCAD (a relancer quand le modele 3D change).
#
#   powershell -ExecutionPolicy Bypass -File scripts\regenerer.ps1
#   powershell -ExecutionPolicy Bypass -File scripts\regenerer.ps1 -Source "C:\...\v1.0\sfika7_v10.py" -Controles "C:\...\controles_v1.0.json"
#
# 1. 01_export_freecad.py  (FreeCADCmd) : maillages, masses, centres de gravite, inerties -> donnees\liens_*.json
# 2. 02_calage_rotors.py                : calage sur le banc moteur                      -> donnees\rotor.json, calage_rotors.md
# 3. 03_generer_sdf.py                  : models\, worlds\, params\, config\
# Ensuite : tests\valider.sh (dans WSL) refait toute la validation en simulation.
param(
    [string]$Source = "",      # script parametrique FreeCAD (defaut : ..\v0.9\sfika7_v09.py)
    [string]$Controles = "",   # fichier de controles associe (defaut : controles_v0.9.json a cote du script)
    [string]$FreeCAD = ""      # dossier bin de FreeCAD (defaut : le plus recent dans C:\Program Files)
)
$ErrorActionPreference = "Stop"
$gz = Split-Path -Parent $PSScriptRoot

if (-not $FreeCAD) {
    $FreeCAD = Get-ChildItem "C:\Program Files" -Directory -Filter "FreeCAD*" -ErrorAction SilentlyContinue |
        Sort-Object Name -Descending | ForEach-Object { Join-Path $_.FullName "bin" } |
        Where-Object { Test-Path (Join-Path $_ "freecadcmd.exe") } | Select-Object -First 1
    if (-not $FreeCAD) { throw "FreeCADCmd.exe introuvable : passer -FreeCAD <dossier bin de FreeCAD>" }
}
$cmd = Join-Path $FreeCAD "freecadcmd.exe"
$py = Join-Path $FreeCAD "python.exe"
$env:SFIKA7_GAZEBO_DIR = $gz
if ($Source) { $env:SFIKA7_SRC = $Source } else { Remove-Item Env:SFIKA7_SRC -ErrorAction SilentlyContinue }
if ($Controles) { $env:SFIKA7_CONTROLES = $Controles } else { Remove-Item Env:SFIKA7_CONTROLES -ErrorAction SilentlyContinue }

Write-Host "1/3 Export FreeCAD (maillages, masses, inerties)..."
$log = Join-Path $gz "donnees\export.log"
if (Test-Path $log) { Remove-Item $log }
& $cmd (Join-Path $PSScriptRoot "01_export_freecad.py") *> $null
if (-not (Test-Path $log)) { throw "L'export FreeCAD n'a rien ecrit (donnees\export.log absent)." }
Get-Content $log -Encoding UTF8 | Write-Host
$etat = Get-Content $log -Encoding UTF8 | Select-Object -Last 1
if ($etat -notlike "EXPORT_OK*") { throw "Export FreeCAD en echec : voir donnees\export.log" }

Write-Host "2/3 Calage des rotors sur le banc..."
& $py (Join-Path $PSScriptRoot "02_calage_rotors.py")
if ($LASTEXITCODE -ne 0) { throw "Calage des rotors en echec" }

Write-Host "3/3 Modeles SDF, mondes, parametres ArduPilot, pont ROS 2..."
& $py (Join-Path $PSScriptRoot "03_generer_sdf.py")
if ($LASTEXITCODE -ne 0) { throw "Generation des SDF en echec" }

if ($etat -ne "EXPORT_OK") { Write-Warning "Le modele 3D ne correspond plus au fichier de controles : verifier les ecarts ci-dessus." }
Write-Host "Termine. Validation en simulation : dans WSL, lancer tests/valider.sh"
