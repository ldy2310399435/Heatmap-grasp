$ErrorActionPreference = 'Stop'
$platformUrl = 'http://127.0.0.1:8772'
$platformDirectory = Split-Path -Parent $MyInvocation.MyCommand.Path
try {
    $platformState = Invoke-RestMethod "$platformUrl/api/state" -TimeoutSec 2
} catch {
    $platformState = $null
}
if (-not $platformState) {
    $linuxScript = (& wsl.exe -d Ubuntu-22.04 --exec wslpath -a (Join-Path $platformDirectory 'start.sh')).Trim()
    Start-Process -FilePath 'wsl.exe' -WindowStyle Hidden -ArgumentList @('-d','Ubuntu-22.04','--exec','/usr/bin/bash','--noprofile','--norc',$linuxScript) -RedirectStandardOutput (Join-Path $platformDirectory 'server.log') -RedirectStandardError (Join-Path $platformDirectory 'server.error.log') | Out-Null
    for ($attempt = 0; $attempt -lt 30; $attempt++) {
        try {
            $platformState = Invoke-RestMethod "$platformUrl/api/state" -TimeoutSec 2
            break
        } catch { Start-Sleep -Seconds 1 }
    }
}
if (-not $platformState) { throw 'The platform could not start. Check server.error.log.' }
Start-Process $platformUrl
Write-Output "IoU platform: $platformUrl"
