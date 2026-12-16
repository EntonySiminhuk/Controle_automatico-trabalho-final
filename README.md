# Controle Digital de um Conversor Estático Buck: Sinal 6

Trabalho final da disciplina de **Controle Automático de Processos**, UTFPR, Câmpus Pato Branco. Grupo 5.

## Introdução

Este trabalho apresenta a modelagem, o projeto, a simulação e a validação experimental de um conversor CC-CC abaixador (**Buck**) controlado digitalmente por um microcontrolador **STM32F411 (Black Pill)**. O objetivo é fazer a tensão de saída seguir o **Sinal 6**: uma rampa periódica (dente de serra) de **50 Hz** que sobe de **6 V a 18 V** em 19 ms e desce de 18 V a 6 V em 1 ms.

Especificações do projeto:

| Parâmetro | Valor |
|---|---|
| Tensão de entrada | E = 24 V ± 6 V |
| Tensão de saída | Vo = 12 V + sinal modulado (6 V a 18 V) |
| Potência de saída | Po ≈ 12 W, com carga R = 15 Ω |
| Chaveamento e amostragem | fs = 7,5 kHz |
| Sinal de referência | rampa de f1 = 50 Hz |

O filtro LC de saída foi dimensionado pela metodologia da banda passante. A realimentação usa um circuito de condicionamento de sinais (divisor resistivo, amplificador diferencial, ajuste de offset e filtro ativo passa-baixas Sallen-Key de 2ª ordem com LM358) que leva a tensão de saída à faixa de 0 a 3,3 V do ADC. O acionamento do MOSFET é isolado por um optoacoplador 6N137.

O controle é um **PID digital com saturação e anti-windup**, validado primeiro no QSPICE e no MATLAB (superdiscretização) e depois embarcado no STM32. Na bancada, os ganhos da simulação deixaram a malha instável por causa das não idealidades do circuito real, e a sintonia experimental chegou a **Kp = Ki = Kd = 0,08**. Com esses ganhos o sistema operou em malha fechada com valor médio de 12 V, amorteceu a ressonância do filtro e rejeitou perturbações na tensão de entrada até 30 V.

## Circuito

Esquemático completo simulado no QSPICE: controlador digital (STM32), acionamento isolado com 6N137, estágio de potência do Buck e condicionamento de sinais com LM358.

![Esquemático do circuito](entregaProjetoFinalGrupo5/imagens/Circuito.png)

Montagem na bancada, em malha fechada com a entrada em 30 V:

![Montagem do circuito na bancada](entregaProjetoFinalGrupo5/imagens/BancadaMalhaFechada30V.jpeg)

## Forma de onda

Tensão na carga medida no osciloscópio, em malha fechada com a entrada em 30 V: 49,9 Hz, mínimo de 6,96 V, máximo de 18,2 V e média de 12,5 V.

![Forma de onda na carga, malha fechada](entregaProjetoFinalGrupo5/imagens/CargaMalhaFechada30V.jpeg)

Resultado da simulação em malha fechada: referência, erro e saída medida.

![Simulação do Sinal 6 em malha fechada](entregaProjetoFinalGrupo5/imagens/sinalMalhaFechada.png)

## Estrutura do repositório

| Pasta | Conteúdo |
|---|---|
| [`entregaProjetoFinalGrupo5`](entregaProjetoFinalGrupo5) | material de entrega: relatório, memorial de cálculos, código final (`main.c`), script MATLAB, arquivo SMath, simulação QSPICE e imagens |
| [`codigo_malha_aberta`](codigo_malha_aberta) | firmware em malha aberta (d = Vref/24), validado em 09/12 |
| [`codigo_completo_malha_fechada`](codigo_completo_malha_fechada) | firmware em malha fechada (PID), proteções, captura e sintonia na bancada: veja o [README](codigo_completo_malha_fechada/README.md) |
| [`SIMULACAO_QSPICE`](SIMULACAO_QSPICE) | simulação do Buck com o bloco C do STM32 |

Documentos principais:

- [Relatório (artigo)](entregaProjetoFinalGrupo5/RelatorioGrupo5_Sinal6.pdf)
- [Memorial de cálculos](entregaProjetoFinalGrupo5/MemorialdeCalculos.pdf)

## Integrantes do grupo

- Lucas Arruda Silva
- Carlos Ribas dos Santos
- Entony Cesar Siminhuk
