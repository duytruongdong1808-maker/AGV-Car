$ErrorActionPreference = 'Stop'
$radarSource = Join-Path $PSScriptRoot 'ros2_ws\src\vehicle_lidar'
$previousPythonPath = $env:PYTHONPATH
try {
    $env:PYTHONPATH = $radarSource + [IO.Path]::PathSeparator + $previousPythonPath
    python -m vehicle_lidar.radar --open-browser @args
    if ($LASTEXITCODE -ne 0) { throw 'Radar failed. Install pyserial: python -m pip install pyserial' }
} finally {
    $env:PYTHONPATH = $previousPythonPath
}
