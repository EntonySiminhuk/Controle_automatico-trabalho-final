# Malha fechada do Buck, Sinal 6 (Black Pill STM32F411)

Controle digital de um conversor Buck que deve seguir o **Sinal 6**: uma rampa que sobe de 6 V a 18 V em 19 ms e desce de 18 V a 6 V em 1 ms (50 Hz). A entrada é fixa em 24 V e a amostragem e o chaveamento são de 7,5 kHz.

Esta pasta guarda o firmware da **malha fechada (PID)** e as ferramentas usadas para validar a medição e sintonizar o controlador no circuito real. O código de **malha aberta** que já funcionava continua em [`../codigo_malha_aberta`](../codigo_malha_aberta), sem alterações.

---

## 1. Hardware e pinos

| Pino da Black Pill | Função | Liga em |
|---|---|---|
| **A6 (PA6)** | TIM3_CH1, PWM de 7,5 kHz (center-aligned) | resistor → pino 2 do 6N137 |
| **A1 (PA1)** | ADC1_IN1, leitura do Vo | saída do condicionamento (**0 a 3,3 V, nunca acima**) |
| **PA0** | botão **KEY** da placa | botão de emergência (já vem na placa) |
| **C13** | LED da placa | pisca a 1 Hz; **aceso fixo indica falha** |
| **G** | GND | GND do condicionamento e pino 3 do 6N137 |

- O 6N137 inverte o sinal, por isso `PWM_INVERTIDO = 1` (CCR = ARR − duty).
- Filtro LC do projeto: L = 5,7 mH e C = 15 µF. A ressonância fica em uns 545 Hz.
- Condicionamento do Vo: `vo_medido = (V_adc − 0,5) / (1/12)`. O offset é de 0,5 V, medido em 0,51 V.

## 2. Constantes (iguais ao bloco C do QSPICE, `SIMULACAO_QSPICE/stm32.cpp`)

| Constante | Valor |
|---|---|
| Clock e timer | 100 MHz (HSE de 25 MHz com PLL), ARR = 6666, o que dá 7,5 kHz |
| Amostras por período | 150: 143 de subida e 7 de descida |
| ADC | 12 bits, EAD = 3,3 V, 56 ciclos de amostragem, PA1 |
| K, OFFSET_ADC, E | 1/12, 0,5 V, 24 V |
| **Ganhos em uso** | **Kp = Ki = Kd = 0,08** (sintonizados na bancada) |
| Ganhos do QSPICE | Kp = 0,18, Ki = 0,14, Kd = 0,4 (**oscilaram no circuito real**) |

## 3. Como o firmware funciona

O laço roda no TIM3, na interrupção do fundo da contagem, a 7,5 kHz:

1. Lê o ADC e calcula `vo_medido`.
2. Calcula a referência `vref = sinal6(n)`.
3. Calcula a ação de controle: em **malha aberta** é `vref`; em **malha fechada** é o PID paralelo com anti-windup.
4. Aplica as **proteções** e a **partida suave**.
5. Converte a ação em CCR, levando em conta a inversão do 6N137.

**Partida suave.** Depois do reset ou de um rearme, a ação é multiplicada por um fator que sobe de 0 a 1 em 0,5 s. Sem os 24 V, ela **para em 20 %** e espera a fonte. Assim, quando a fonte entra, o degrau no LC é pequeno.

**Malha automática (`MALHA_AUTO = 1`).** Com a partida concluída e o `vo_medio` acima de 3 V por 0,1 s, o PID liga sozinho e sem salto, porque o integrador começa na ação atual. Se a fonte cair, a malha abre e a partida suave é refeita quando ela voltar.

**Flag de falha travada.** Quando dispara, põe o PWM em 0 % (chave aberta), abre a malha e acende o LED fixo. Só volta com `python malha.py rearma`.

| Código | Causa | Quando vale |
|---|---|---|
| 1 | Vo medido > 22 V | malha fechada (em malha aberta o limite é 28 V, por causa do pico do LC na partida) |
| 2 | Vo medido < −2 V, ou seja, oscilação | malha fechada |
| 3 | \|erro\| > 8 V por 4 ms seguidos | malha fechada |
| 4 | botão KEY (PA0) apertado | sempre |

## 4. Arquivos

| Arquivo | O que é |
|---|---|
| `main.c`, `startup.c`, `f411.ld` | firmware em registradores, sem HAL |
| `gravar.ps1` | compila com o gcc do STM32CubeIDE e grava pelo ST-Link (`-SoCompilar`, `-SoGravar`) |
| `malha.py` | `status`, `liga [Kp Ki Kd]`, `desliga` e `rearma` pelo ST-Link, sem regravar |
| `captura.py` | dispara a captura de **5 períodos** (750 amostras) no buffer do firmware e gera `captura_vo.csv` e `captura_vo.svg` |
| `varredura.py` | testa vários conjuntos de ganhos em sequência e para no primeiro que der falha |
| `captura_*.csv` / `.svg` | capturas feitas na bancada (seção 6) |
| `buck_validacao.elf` | binário gravado |

Os scripts Python leem os endereços das variáveis direto do `.elf`, com o `arm-none-eabi-nm`. Por isso continuam funcionando depois de recompilar.

```powershell
.\gravar.ps1                       # compila e grava
python malha.py status             # estado, falha, ganhos, Vo médio
python malha.py liga 0.08 0.08 0.08
python malha.py rearma             # limpa a falha (a malha volta aberta e fecha sozinha)
python captura.py "titulo"         # 5 períodos -> captura_vo.svg
python varredura.py "0.05,0.05,0" "0.08,0.08,0"
```

## 5. Histórico: o que aconteceu, na ordem

### 5.1 Validação da leitura do ADC (malha aberta, sem controle)
- O ADC lia ~0,83 V com variação de 0,4 a 1,5 V. **O PA1 lia a mesma coisa com o pino ligado ao G.**
- Pela pesquisa (fóruns da ST), um ADC "aterrado" que lê ~1000 contagens indica que **o pino não está realmente em 0 V**. A entrada do ADC precisa de uma fonte de baixa impedância.
- Testes que localizaram o defeito:
  - os pinos B3 a B9, testados como entradas digitais com pull-up, liam 1 mesmo com o curto;
  - com **outro jumper** no B9, o pino leu 0;
  - com o jumper suspeito no B9, voltou a ler 1.
- **Causa: jumpers abertos.** Com um jumper bom, o A1 aterrado leu **0,001 V**.
- Na primeira placa, o VREFINT lia 1,44 V, quando o certo é ~1,21 V. Isso dá um **VDDA de 2,79 V** (o pino 3V3 media ~2 V), e o ADC lia 18 % alto. **Trocar de placa resolveu:** na placa nova, VDDA = 3,32 V e VREFINT = 1,212 V.
- Resultado final, sem os 24 V: **A1 = 0,510 V**, igual ao osciloscópio (0,51 V), com ruído de ±0,02 V.

### 5.2 Malha aberta com 24 V (referência para comparar)
- Vo médio de 12,2 a 14,1 V, seguindo a subida da rampa.
- **Na descida de 1 ms, o LC não acompanha:** o Vo passa do ponto, cai até ~2,6 V e oscila com período de ~1,8 ms, que é a ressonância do LC.
- Ao ligar os 24 V com o PWM na rampa cheia, o LC dá um pico de **24 a 28 V**.

### 5.3 PID do QSPICE (Kp 0,18, Ki 0,14, Kd 0,4)
- **Instável no circuito real:** o Vo medido foi de −5,7 a 30,9 V, oscilando com período de ~1,7 ms, perto da ressonância do LC. O PID foi desligado na hora.
- Causas prováveis:
  - **atraso de uma amostra**: o ADC é lido num período e o PWM novo só vale no seguinte;
  - o derivativo amplifica o ruído do ADC;
  - o amortecimento real do LC é diferente do simulado.

### 5.4 Sintonia na bancada (`varredura.py`)

| Kp | Ki | Kd | Resultado | Vo (média de cada ponto da rampa) | Erro RMS |
|---|---|---|---|---|---|
| 0,05 | 0,02 | 0 | estável, mas lento | 10,8 a 14,2 V | 3,26 V |
| 0,05 | 0,05 | 0 | estável | 8,5 a 15,8 V | 2,83 V |
| 0,08 | 0,08 | 0 | estável | 7,0 a 17,7 V | 2,53 V |
| 0,08 | 0,08 | 0,03 | estável | 7,1 a 17,7 V | 2,54 V |
| **0,08** | **0,08** | **0,08** | **estável, escolhido** | **7,0 a 17,5 V** | **2,51 V** |
| 0,10 | 0,10 | 0,05 | ✘ desarmou por sobretensão (22,4 V) | — | — |
| 0,06 | 0,12 | 0,03 | ✘ desarmou por sobretensão (23,1 V) | — | — |

- Com o PID escolhido, o **Vo médio fica em 12,00 V exatos**. O integrador corrige o erro de média que a malha aberta tinha.
- **Quem limita a estabilidade é o Ki:** com Ki ≥ 0,10 a malha oscila. O Kd quase não muda o resultado.
- Mesmo estável, há uma ondulação de ~2,5 V pico a pico na subida, com período de ~2,4 ms. Ou seja, os ganhos estão perto do limite.
- Os ganhos do QSPICE são cerca de **2 vezes maiores** que o limite medido no circuito real.

### 5.5 Problemas de bancada encontrados
- **Jumpers abertos:** foram a causa de "o ADC não lê" e de "o PWM não chega no optoacoplador". Teste cada jumper no apito do multímetro.
- **ST-Link:** desconecta do USB com frequência e tem mau contato nos fios do SWD. O `malha.py` repete as leituras e confere as escritas.
- **Fonte de 24 V:** entra em proteção nos desarmes e nas regravações (quando o PWM para e volta de repente). A partida suave e o limite de 28 V em malha aberta foram criados por causa disso.
- **Capacitores da saída:** já houve picos de 24 a 28 V. Confira a tensão nominal deles.

## 6. Capturas
- `captura_vo_malha_aberta.svg`: malha aberta, logo antes de fechar a malha.
- `captura_pid_0.08_0.08_0.08.svg`: **PID escolhido**.
- `captura_pid_*.svg` / `.csv`: os outros pontos da varredura.

Cada CSV tem as colunas `t_ms; adc; vo_medido_V; vref_V`, com 750 amostras a 7,5 kHz e começando em n = 0.

## 7. Próximos passos
1. Capturar o PID automático com os 24 V ligados, depois da partida suave, e comparar com a malha aberta.
2. Investigar o atraso de uma amostra. Por exemplo, ler o ADC disparado pelo próprio TIM3 no topo da contagem, para ganhar meio período, e reavaliar os ganhos.
3. Registrar no relatório a diferença entre os ganhos do QSPICE e os reais, explicando o atraso e o amortecimento do LC.
