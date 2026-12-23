$ErrorActionPreference = 'Stop'
$platformUrl = 'http://127.0.0.1:8775'
$dir = Split-Path -Parent $MyInvocation.MyCommand.Path
$serverPy = Join-Path $dir 'server.py'
$logOut = Join-Path $dir 'server.log'
$logErr = Join-Path $dir 'server.error.log'

$healthy = $false
try {
    $res = Invoke-RestMethod "$platformUrl/api/health" -TimeoutSec 2
    if ($res.ok) { $healthy = $true }
} catch {
    $healthy = $false
}

if (-not $healthy) {
    Start-Process -FilePath 'python' -ArgumentList @($serverPy, '--host', '127.0.0.1', '--port', '8775') -WorkingDirectory $dir -WindowStyle Hidden -RedirectStandardOutput $logOut -RedirectStandardError $logErr | Out-Null
    for ($i = 0; $i -lt 20; $i++) {
        Start-Sleep -Milliseconds 300
        try {
            $res = Invoke-RestMethod "$platformUrl/api/health" -TimeoutSec 2
            if ($res.ok) { $healthy = $true; break }
        } catch {}
    }
}

if (-not $healthy) {
    throw "TCP 标定平台启动失败，请查看日志: $logErr"
}

Start-Process $platformUrl
Write-Output "TCP Calibration Platform: $platformUrl"
