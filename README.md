# Controle_automatico-trabalho-final

Controle digital de um conversor Buck (24 V de entrada, 7,5 kHz) que segue o Sinal 6, com uma Black Pill STM32F411.

| Pasta | Conteúdo |
|---|---|
| [`codigo_principal`](codigo_principal) | malha aberta (d = Vref/24), validada em 09/12 |
| [`malha_fechada_validacao`](malha_fechada_validacao) | malha fechada (PID), proteções, captura e sintonia na bancada: veja o [README](malha_fechada_validacao/README.md) |
| [`SIMULACAO_QSPICE`](SIMULACAO_QSPICE) | simulação do Buck com o bloco C do STM32 |
