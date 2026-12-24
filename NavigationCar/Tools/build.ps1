param([string]$UV4 = 'D:\keil\UV4\UV4.exe')
$ErrorActionPreference = 'Stop'
$root = Split-Path $PSScriptRoot -Parent
$project = Join-Path $root 'MDK-ARM\NavigationCar.uvprojx'
$log = Join-Path $root 'MDK-ARM\build.log'
if (-not (Test-Path -LiteralPath $UV4)) { throw "Keil uVision not found: $UV4" }
$process = Start-Process -FilePath $UV4 -ArgumentList @('-b', ('"' + $project + '"'), '-o', ('"' + $log + '"')) -WindowStyle Hidden -Wait -PassThru
if (Test-Path -LiteralPath $log) { Get-Content -LiteralPath $log }
if ($process.ExitCode -gt 1) { throw "Keil build failed: $($process.ExitCode)" }
