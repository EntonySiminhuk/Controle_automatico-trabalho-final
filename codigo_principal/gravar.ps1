# Compila o main.c desta pasta e grava no STM32F411 pelo ST-Link.
# Usa o gcc e o STM32_Programmer_CLI do STM32CubeIDE 2.2 e os drivers HAL
# de ..\projeto_cubeide\buck_malha_fechada (nao mova essa pasta).
#   .\gravar.ps1              -> compila e grava
#   .\gravar.ps1 -SoCompilar  -> so compila
#   .\gravar.ps1 -SoGravar    -> grava o .elf que ja existe
param([switch]$SoCompilar, [switch]$SoGravar)
$ErrorActionPreference = 'Stop'

$plug = 'B:\PROGRAMAS\ST\STM32CubeIDE_2.2.0\STM32CubeIDE\plugins'
$gcc  = Get-ChildItem $plug -Recurse -Filter arm-none-eabi-gcc.exe | Select-Object -First 1 -ExpandProperty FullName
$cli  = Get-ChildItem $plug -Recurse -Filter STM32_Programmer_CLI.exe | Select-Object -First 1 -ExpandProperty FullName

Set-Location $PSScriptRoot
$elf  = Join-Path $PSScriptRoot 'buck_malha_aberta.elf'
$proj = Resolve-Path (Join-Path $PSScriptRoot '..\projeto_cubeide\buck_malha_fechada')

if (-not $SoGravar) {
    $src = @(
        (Join-Path $PSScriptRoot 'main.c'),
        "$proj\Core\Src\stm32f4xx_hal_msp.c",
        "$proj\Core\Src\stm32f4xx_it.c",
        "$proj\Core\Src\system_stm32f4xx.c",
        "$proj\Core\Src\syscalls.c",
        "$proj\Core\Src\sysmem.c",
        "$proj\Core\Startup\startup_stm32f411ceux.s"
    ) + (Get-ChildItem "$proj\Drivers\STM32F4xx_HAL_Driver\Src\*.c" | ForEach-Object FullName)

    $flags = '-mcpu=cortex-m4','-mthumb','-mfpu=fpv4-sp-d16','-mfloat-abi=hard','-O2','-g','-Wall',
             '-ffunction-sections','-fdata-sections','-DUSE_HAL_DRIVER','-DSTM32F411xE',
             "-I$proj\Core\Inc","-I$proj\Drivers\STM32F4xx_HAL_Driver\Inc",
             "-I$proj\Drivers\CMSIS\Device\ST\STM32F4xx\Include","-I$proj\Drivers\CMSIS\Include"

    & $gcc @flags @src -T "$proj\STM32F411CEUX_FLASH.ld" --specs=nano.specs '-Wl,--gc-sections' -lc -lm -o $elf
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
