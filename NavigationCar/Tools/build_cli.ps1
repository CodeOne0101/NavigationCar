param([string]$CompilerBin = 'D:\keil\ARM\ARMCLANG\bin')
$ErrorActionPreference = 'Stop'
$root = Split-Path $PSScriptRoot -Parent
$out = Join-Path $root 'MDK-ARM\Objects'
New-Item -ItemType Directory -Path $out -Force | Out-Null
[xml]$project = Get-Content -LiteralPath "$root\MDK-ARM\NavigationCar.uvprojx" -Raw
$includes = $project.Project.Targets.Target.TargetOption.TargetArmAds.Cads.VariousControls.IncludePath.Split(';')
$includeArgs = @($includes | ForEach-Object { '-I' + [IO.Path]::GetFullPath((Join-Path "$root\MDK-ARM" $_)) })
$objects = @()
foreach ($file in $project.SelectNodes('//Groups/Group/Files/File')) {
    $source = [IO.Path]::GetFullPath((Join-Path "$root\MDK-ARM" $file.FilePath))
    $object = Join-Path $out ([IO.Path]::GetFileNameWithoutExtension($source) + '.o')
    if ($file.FileType -eq '2') {
        & "$CompilerBin\armasm.exe" --cpu Cortex-M4 --fpu FPv4-SP --apcs interwork -g -o $object $source
    } else {
        & "$CompilerBin\armclang.exe" --target=arm-arm-none-eabi -mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -std=c99 -O1 -g -ffunction-sections -fdata-sections -Wall -Wextra -Wno-unused-parameter -Wno-missing-field-initializers -DUSE_HAL_DRIVER -DSTM32F407xx @includeArgs -c $source -o $object
    }
    if ($LASTEXITCODE) { throw "Compile failed: $source" }
    $objects += $object
}
$axf = Join-Path $out 'NavigationCar.axf'
& "$CompilerBin\armlink.exe" --cpu Cortex-M4.fp --scatter "$root\MDK-ARM\NavigationCar.sct" --entry Reset_Handler --map --list "$out\NavigationCar.map" --output $axf @objects
if ($LASTEXITCODE) { throw 'Link failed' }
& "$CompilerBin\fromelf.exe" --i32combined --output "$out\NavigationCar.hex" $axf
if ($LASTEXITCODE) { throw 'HEX export failed' }
Write-Output "Build succeeded: $axf"
