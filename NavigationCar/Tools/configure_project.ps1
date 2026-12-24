$ErrorActionPreference = 'Stop'
$root = Split-Path $PSScriptRoot -Parent
$project = Join-Path $root 'MDK-ARM\NavigationCar.uvprojx'
[xml]$xml = Get-Content -LiteralPath $project -Raw
$target = $xml.Project.Targets.Target
$target.TargetName = 'NavigationCar'
$options = $target.TargetOption
$options.TargetCommonOption.OutputName = 'NavigationCar'
$options.TargetCommonOption.OutputDirectory = 'Objects\'
$options.TargetCommonOption.ListingPath = 'Listings\'
$options.TargetCommonOption.Cpu = 'IRAM(0x20000000-0x2001BFFF) IRAM2(0x2001C000-0x2001FFFF) IROM(0x8000000-0x80FFFFF) CLOCK(168000000) FPU2 CPUTYPE("Cortex-M4") TZ'
foreach ($stage in @('BeforeCompile','BeforeMake','AfterMake')) {
    $node = $options.TargetCommonOption.$stage
    if ($node) { $node.RunUserProg1 = '0'; $node.RunUserProg2 = '0' }
}
$inc = @('Core/Inc','BSP','Modules','Application','Config','USB_DEVICE/App','USB_DEVICE/Target',
    'Drivers/STM32F4xx_HAL_Driver/Inc','Drivers/STM32F4xx_HAL_Driver/Inc/Legacy',
    'Drivers/CMSIS/Device/ST/STM32F4xx/Include','Drivers/CMSIS/Include',
    'Middlewares/ST/STM32_USB_Device_Library/Core/Inc',
    'Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc')
$options.TargetArmAds.Cads.VariousControls.IncludePath = ($inc | ForEach-Object { '../' + $_ }) -join ';'
$groups = $target.SelectSingleNode('Groups')
$groups.RemoveAll()
function Add-Group([string]$name, [string[]]$paths) {
    $group = $xml.CreateElement('Group')
    $gn = $xml.CreateElement('GroupName'); $gn.InnerText = $name; [void]$group.AppendChild($gn)
    $files = $xml.CreateElement('Files'); [void]$group.AppendChild($files)
    foreach ($path in $paths) {
        if (-not (Test-Path -LiteralPath (Join-Path "$root\MDK-ARM" $path))) { throw "Missing source: $path" }
        $file = $xml.CreateElement('File')
        foreach ($item in @(@('FileName',[IO.Path]::GetFileName($path)), @('FileType',$(if ($path.EndsWith('.s')) {'2'} else {'1'})), @('FilePath',$path))) {
            $node = $xml.CreateElement($item[0]); $node.InnerText = $item[1]; [void]$file.AppendChild($node)
        }
        [void]$files.AppendChild($file)
    }
    [void]$groups.AppendChild($group)
}
Add-Group 'Startup' @('startup_stm32f407xx.s')
foreach ($folder in @('Core/Src','BSP','Modules','Application','USB_DEVICE/App','USB_DEVICE/Target')) {
    $paths = Get-ChildItem -LiteralPath (Join-Path $root $folder) -Filter '*.c' | ForEach-Object { '../' + $folder + '/' + $_.Name }
    Add-Group $folder @($paths)
}
$hal = @('hal','hal_can','hal_cortex','hal_dma','hal_exti','hal_flash','hal_flash_ex','hal_flash_ramfunc',
    'hal_gpio','hal_pcd','hal_pcd_ex','hal_pwr','hal_pwr_ex','hal_rcc','hal_rcc_ex','ll_usb')
Add-Group 'HAL' @($hal | ForEach-Object { '../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_' + $_ + '.c' })
Add-Group 'USB Library' @(
    '../Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_core.c',
    '../Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ctlreq.c',
    '../Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ioreq.c',
    '../Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Src/usbd_cdc.c')
foreach ($info in $xml.SelectNodes('//targetInfo')) { $info.SetAttribute('name','NavigationCar') }
# uVision's project reader requires UTF-8 without the BOM emitted by XmlDocument.Save(path).
$settings = New-Object System.Xml.XmlWriterSettings
$settings.Encoding = New-Object System.Text.UTF8Encoding($false)
$settings.Indent = $true
$settings.NewLineChars = "`r`n"
$writer = [System.Xml.XmlWriter]::Create($project, $settings)
try { $xml.Save($writer) } finally { $writer.Dispose() }
Write-Output "Updated $project"
