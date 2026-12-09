# Código principal: Buck, Sinal 6 em malha aberta (Black Pill STM32F411)

Este é o código de malha aberta que funcionou na placa em 08/12 à tarde.
É uma cópia de `codigo micro/sinal6_malha_aberta/main.c`.

## O que faz
- PWM de **7500 Hz** no **PA6 (A6)**: TIM3 center-aligned, ARR = 6400, clock de 96 MHz.
- Rampa do **Sinal 6** com entrada fixa em 24 V e sem controle: d = Vref / 24.
  - Subida de 6 V a 18 V em cerca de 19 ms (143 amostras).
  - Descida de 18 V a 6 V em cerca de 1 ms (7 amostras).
  - O ciclo de 150 amostras se repete a cada 20 ms (50 Hz).
- `PWM_INVERTIDO = 1` compensa a inversão do 6N137. Por isso o próprio A6 mostra o pulso indo de 75 % a 25 %. A forma de onda certa aparece em Vo.
- O LED do **PC13** pisca a 1 Hz quando o firmware está rodando.
- Se o cristal de 25 MHz não partir, o código usa o oscilador interno (HSI) e continua em 96 MHz.

## Pinos
| Pino da placa | Função |
|---|---|
| A6 (PA6) | PWM → resistor → pino 2 do 6N137 |
| G | GND, ligado ao pino 3 do 6N137 |
| C13 | LED da placa |

## Gravar
Com o ST-Link ligado e a **fonte de 24 V desligada**, rode no PowerShell, dentro desta pasta:
```powershell
.\gravar.ps1
```
- `.\gravar.ps1 -SoGravar`: grava o `buck_malha_aberta.elf` que já está pronto, sem compilar.
- `.\gravar.ps1 -SoCompilar`: só compila.

Se o PowerShell bloquear o script: `powershell -ExecutionPolicy Bypass -File .\gravar.ps1`.

O script usa os drivers HAL de `..\projeto_cubeide\buck_malha_fechada`. Não mova essa pasta.

Ajustes no topo do `main.c`:
- `PWM_INVERTIDO`: troque para `0` se o driver não inverter o sinal.
- `E_FONTE`: tensão da fonte.
