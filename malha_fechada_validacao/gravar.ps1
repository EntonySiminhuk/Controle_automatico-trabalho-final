# Compila o main.c desta pasta (STM32F411, sem HAL) e grava pelo ST-Link.
# Usa so o gcc e o STM32_Programmer_CLI do STM32CubeIDE 2.2.
#   .\gravar.ps1              -> compila e grava
#   .\gravar.ps1 -SoCompilar  -> so compila
#   .\gravar.ps1 -SoGravar    -> grava o .elf que ja existe
param([switch]$SoCompilar, [switch]$SoGravar)
$ErrorActionPreference = 'Stop'

$plug = 'B:\PROGRAMAS\ST\STM32CubeIDE_2.2.0\STM32CubeIDE\plugins'
$gcc  = Get-ChildItem $plug -Recurse -Filter arm-none-eabi-gcc.exe | Select-Object -First 1 -ExpandProperty FullName
$cli  = Get-ChildItem $plug -Recurse -Filter STM32_Programmer_CLI.exe | Select-Object -First 1 -ExpandProperty FullName

Set-Location $PSScriptRoot
$elf = Join-Path $PSScriptRoot 'buck_validacao.elf'

if (-not $SoGravar) {
    $flags = '-mcpu=cortex-m4','-mthumb','-mfpu=fpv4-sp-d16','-mfloat-abi=hard','-O2','-g','-Wall',
             '-ffunction-sections','-fdata-sections','-fno-tree-loop-distribute-patterns'
    & $gcc @flags main.c startup.c -T f411.ld -nostdlib -nostartfiles '-Wl,--gc-sections' -lgcc -o $elf
    if ($LASTEXITCODE -ne 0) { throw 'Falha na compilacao' }
    & (Join-Path (Split-Path $gcc) 'arm-none-eabi-size.exe') $elf
}

if (-not $SoCompilar) {
    & $cli -c port=SWD mode=UR -w $elf -v -rst
    if ($LASTEXITCODE -ne 0) { throw 'Falha na gravacao' }
    # Reset extra: as vezes o reset do fim da gravacao deixa o micro parado
    & $cli -c port=SWD mode=HOTPLUG -rst | Out-Null
    Write-Host 'Gravado. O LED do PC13 deve piscar a 1 Hz.'
}
