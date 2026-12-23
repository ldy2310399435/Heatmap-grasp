$ErrorActionPreference = 'Stop'
$viewerDirectory = Split-Path -Parent $MyInvocation.MyCommand.Path
Set-Location -LiteralPath $viewerDirectory
$viewerEnvironment = Join-Path $viewerDirectory '.pixi\envs\default'
$viewerPython = Join-Path $viewerEnvironment 'python.exe'
if (-not (Test-Path -LiteralPath $viewerPython -PathType Leaf)) {
    $viewerManifest = (Join-Path $viewerDirectory 'pixi.toml').Replace("'", "''")
    throw "Viewer environment is missing: $viewerPython`nPrepare it in PowerShell with:`n  pixi install --manifest-path '$viewerManifest'`nThen rerun this script. If 'pixi' is unavailable, install Pixi and add it to PATH first."
}
$environmentBins = @(
    $viewerEnvironment,
    (Join-Path $viewerEnvironment 'Scripts'),
    (Join-Path $viewerEnvironment 'Library\bin')
)
$env:PATH = ($environmentBins -join ';') + ';' + $env:PATH
$env:CONDA_PREFIX = $viewerEnvironment
& $viewerPython (Join-Path $viewerDirectory 'realtime_viewer.py') @args
