# terminal_robot.ps1 - Terminal serie minimal pour le shell du robot (USART2, 115200 bauds)
# Usage :  .\terminal_robot.ps1          (choisit le port USB tout seul)
#          .\terminal_robot.ps1 COM5     (force un port)
# Tape une commande puis Entree (ex : help, ia). "exit" pour quitter.
param([string]$Port = "")

if (-not $Port) {
    # Ports serie qui ne sont PAS du Bluetooth (la carte arrive en "USB" / "STLink")
    $usb = Get-CimInstance Win32_PnPEntity |
        Where-Object { $_.Name -match '\((COM\d+)\)' -and $_.Name -notmatch 'Bluetooth' } |
        ForEach-Object { if ($_.Name -match '\((COM\d+)\)') { [pscustomobject]@{ Port = $Matches[1]; Nom = $_.Name } } }
    if (-not $usb) {
        Write-Host "Aucune carte trouvee. Branche le robot en USB (ST-Link) puis relance." -ForegroundColor Red
        Write-Host "Ports vus :" ([System.IO.Ports.SerialPort]::GetPortNames() -join ', ')
        exit 1
    }
    $usb | ForEach-Object { Write-Host "Trouve : $($_.Nom)" }
    $Port = @($usb)[0].Port
}

$sp = New-Object System.IO.Ports.SerialPort $Port, 115200, 'None', 8, 'One'
$sp.NewLine = "`r`n"
$sp.ReadTimeout = 50
try { $sp.Open() } catch { Write-Host "Impossible d'ouvrir $Port : $($_.Exception.Message)" -ForegroundColor Red; exit 1 }
Write-Host "Connecte a $Port (115200). Tape 'help' pour la liste, 'ia' pour tester l'IA, 'exit' pour quitter." -ForegroundColor Green

function Read-Robot([int]$attenteMs) {
    $fin = (Get-Date).AddMilliseconds($attenteMs)
    while ((Get-Date) -lt $fin) {
        $txt = $sp.ReadExisting()
        if ($txt) { Write-Host -NoNewline $txt -ForegroundColor Cyan; $fin = (Get-Date).AddMilliseconds(300) }
        Start-Sleep -Milliseconds 30
    }
}

try {
    Read-Robot 500
    while ($true) {
        $ligne = Read-Host "robot"
        if ($ligne -eq 'exit') { break }
        $sp.Write("$ligne`r`n")
        Read-Robot 1500
        Write-Host ""
    }
} finally { $sp.Close(); Write-Host "Port ferme." }
