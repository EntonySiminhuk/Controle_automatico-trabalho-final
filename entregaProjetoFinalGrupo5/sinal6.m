clear all;
close all;
clc;

%% 1. Parametros do Filtro LC (Componentes reais do projeto)
f1 = 1 / 20e-3;                 % 50 Hz (Sinal 6)
fs = 7500;                      % 7,5 kHz (Sinal 6)
R  = 15;                        % Carga (Ohms)

% Componentes comerciais escolhidos
L = 5.7e-3;                     % 5,7 mH
C = 14.7e-6;                    % 14,7 uF (use 15e-6 se quiser igual ao QSPICE)

w_LC    = 1 / sqrt(L * C);
f_LC    = w_LC / (2 * pi);
zeta_LC = (1 / (2 * R)) * sqrt(L / C);

% Amostragem e superdiscretizacao
Ts  = 1 / fs;
P   = 100;                      % pontos por periodo de chaveamento
Tsc = Ts / P;                   % passo pseudocontinuo

fprintf('f_LC = %.2f Hz | zeta_LC = %.3f\n', f_LC, zeta_LC);

%% 2. Discretizacao (Planta LC e Filtro Sallen-Key)
s = tf('s');

% Filtro LC
Gs_LC = (w_LC^2) / (s^2 + 2 * zeta_LC * w_LC * s + w_LC^2);
Gz_LC = c2d(Gs_LC, Tsc);
[nG_LC, dG_LC] = tfdata(Gz_LC, 'v');

nG_LC1 = nG_LC(1); nG_LC2 = nG_LC(2); nG_LC3 = nG_LC(3);
dG_LC1 = dG_LC(1); dG_LC2 = dG_LC(2); dG_LC3 = dG_LC(3);

% Filtro Passa-Baixas Sallen-Key (2a ordem, Butterworth)
zeta_PB = 0.707;                % Q = 0.707 (conforme calculadora do memorial)
alfa    = 0.75;
f_LC_id = sqrt(f1 * fs);        % 612,37 Hz (alvo do memorial)
f_PB    = alfa * sqrt(fs * f_LC_id); % ~1607,3 Hz
w_PB    = 2 * pi * f_PB;

Gs_PB = (w_PB^2) / (s^2 + 2 * zeta_PB * w_PB * s + w_PB^2);
Gz_PB = c2d(Gs_PB, Tsc);
[nG_PB, dG_PB] = tfdata(Gz_PB, 'v');

nG_PB1 = nG_PB(1); nG_PB2 = nG_PB(2); nG_PB3 = nG_PB(3);
dG_PB1 = dG_PB(1); dG_PB2 = dG_PB(2); dG_PB3 = dG_PB(3);

figure;
bode(Gs_LC, Gs_PB);
legend('G_{LC}(s)', 'G_{PB}(s)');
title('Resposta em Frequencia dos Filtros');
grid on;

%% 3. Configuracao da Simulacao (Sinal 6)
T_sinal   = 20e-3;              % periodo do Sinal 6 (20 ms)
Ps        = 5;                  % numero de periodos simulados
Naq       = round(fs * T_sinal);% 150 amostras por periodo
N_subida  = 143;                % 19 ms de subida
N_descida = Naq - N_subida;     % 1 ms de descida (7 amostras)
VO_BASE   = 6;
VO_PICO   = 18;

N   = Ps * Naq;
Nsc = N * P;

% Parametros do PWM, Condicionamento e ADC
NbitsADC = 12;
Q        = 2^NbitsADC - 1;      % 4095 (ADC 12 bits STM32)
E_nom    = 24;                  % tensao nominal de entrada
EAD      = 3.3;                 % fundo de escala do ADC
K        = 1/12;                % ganho do divisor resistivo
offset   = 0.5;                 % offset de 0,5 V

% Vetores auxiliares
tk   = zeros(1, N);
x    = zeros(1, N);             % referencia (Sinal 6)
e    = zeros(1, N);             % erro
ym   = zeros(1, N + 1);         % leitura reconstruida no STM32
y    = zeros(1, Nsc);           % tensao real de saida Vout
yng  = zeros(1, Nsc);
yf   = zeros(1, Nsc);
yns  = zeros(1, Nsc);
ynsT = zeros(1, N);
ymQ  = zeros(1, N);

PWM    = zeros(1, Nsc);
d_inv  = zeros(1, N);           % duty invertido (6N137)
d_real = zeros(1, N);           % duty efetivo no Buck (%)
uP     = zeros(1, N);
uI     = zeros(1, N);
uD     = zeros(1, N);
uPID   = zeros(1, N);

%% 4. Ganhos do PID (ajuste manual)
Kp = 0.10;
Ki = 0.12;
Kd = 0.15;

% Inicializacao igual ao stm32.cpp (integrador parte de 6 V)
uI(2) = VO_BASE;
ym(3) = VO_BASE;

%% 5. Laco Principal de Simulacao
for k = 3:N
    tk(k) = (k - 3) * Ts;

    % Geracao do Sinal 6 (identico ao stm32.cpp)
    n = mod(k - 3, Naq);
    if n <= N_subida
        x(k) = VO_BASE + (VO_PICO - VO_BASE) * (n / N_subida);
    else
        x(k) = VO_PICO - (VO_PICO - VO_BASE) * ((n - N_subida) / N_descida);
    end

    % Tensao de entrada (descomente a linha de baixo para testar perturbacao +/- 6V)
    E_atual = E_nom;
    % E_atual = E_nom + 6 * sin(2 * pi * 5 * tk(k));

    % Erro
    e(k) = x(k) - ym(k);

    % PID paralelo
    uP(k)   = Kp * e(k);
    uI(k)   = uI(k - 1) + Ki * e(k);
    uD(k)   = Kd * (e(k) - e(k - 1));
    uPID(k) = uP(k) + uI(k) + uD(k);

    % Saturacao com anti-windup (0 .. E_nom)
    if uPID(k) > E_nom
        uPID(k) = E_nom;
        uI(k)   = uI(k - 1);
    elseif uPID(k) < 0
        uPID(k) = 0;
        uI(k)   = uI(k - 1);
    end

    % Duty cycle (com inversao do 6N137)
    d_calc    = (uPID(k) / E_nom) * P;
    d_real(k) = 100 * d_calc / P;
    d_inv(k)  = max(0, min(P, P - d_calc));

    % Superdiscretizacao da planta e do condicionamento
    for cc = 1:P
        kc = (k - 1) * P + cc;

        if cc <= d_inv(k)
            PWM(kc) = 0;
        else
            PWM(kc) = E_atual;
        end

        % Filtro LC
        y(kc) = (1 / dG_LC1) * (-dG_LC2 * y(kc - 1) - dG_LC3 * y(kc - 2) + ...
                nG_LC1 * PWM(kc) + nG_LC2 * PWM(kc - 1) + nG_LC3 * PWM(kc - 2));

        % Divisor resistivo (K = 1/12)
        yng(kc) = K * y(kc);

        % Filtro Sallen-Key
        yf(kc) = (1 / dG_PB1) * (-dG_PB2 * yf(kc - 1) - dG_PB3 * yf(kc - 2) + ...
                 nG_PB1 * yng(kc) + nG_PB2 * yng(kc - 1) + nG_PB3 * yng(kc - 2));

        % Soma do offset (0,5 V)
        yns(kc) = yf(kc) + offset;
    end

    % Sample and Hold + limitacao do ADC (0 .. 3,3 V)
    v_adc = max(0, min(EAD, yns(kc)));
    ynsT(k) = v_adc;

    % Quantizacao 12 bits e reconstrucao no STM32
    ymQ(k)    = round((v_adc / EAD) * Q);
    ym(k + 1) = (((ymQ(k) / Q) * EAD) - offset) / K;
end

%% 6. Graficos de Resultados (Sinal 6)
figure;
subplot(3,1,1);
plot(tk*1e3, x, 'LineWidth', 1.2);
ylabel('Referencia (V)');
title('Sinal 6 - Malha Fechada');
grid on;

subplot(3,1,2);
plot(tk*1e3, e, 'LineWidth', 1.1);
ylabel('Erro e(k) (V)');
grid on;

subplot(3,1,3);
hold on;
plot(tk*1e3, x, 'r--', 'LineWidth', 1.3);
plot(tk*1e3, ym(1:N), 'b', 'LineWidth', 1.4);
ylabel('Tensao (V)');
xlabel('Tempo (ms)');
legend('Referencia x(k)', 'Saida medida y_m(k)');
grid on;

figure;
subplot(3,1,1);
plot(tk*1e3, uPID, 'm', 'LineWidth', 1.2);
ylabel('u_{PID} (V)');
title('Acao de Controle');
grid on;

subplot(3,1,2);
plot(tk*1e3, d_real, 'g', 'LineWidth', 1.2);
ylim([-5 105]);
ylabel('Duty cycle (%)');
title('Razao Ciclica Efetiva no Buck');
grid on;

subplot(3,1,3);
hold on;
plot(tk*1e3, uP, 'LineWidth', 1);
plot(tk*1e3, uI, 'LineWidth', 1);
plot(tk*1e3, uD, 'LineWidth', 1);
legend('P', 'I', 'D', 'Location', 'best');
xlabel('Tempo (ms)');
ylabel('Termos (V)');
grid on;

%% 7. Resposta ao Degrau: Calculado vs. Simulado (Degrau de 12 V)
V_degrau = 12;                  % amplitude do degrau (V)
T_deg    = 20e-3;               % janela de simulacao (20 ms)
N_deg    = round(fs * T_deg);
Nsc_deg  = N_deg * P;

t_deg_k  = (0:N_deg-1) * Ts;
t_deg_sc = (0:Nsc_deg-1) * Tsc;

% --- 7.1 Malha Aberta (Filtro LC) ---
% Calculado (continuo)
y_ma_calc = V_degrau * step(Gs_LC, t_deg_sc);

% Simulado (chaveado com duty fixo de 50%)
y_ma_sim   = zeros(1, Nsc_deg);
PWM_ma     = zeros(1, Nsc_deg);
d_fixo_inv = P * (1 - V_degrau / E_nom);

for k = 1:N_deg
    for cc = 1:P
        kc = (k - 1) * P + cc;
        if cc <= d_fixo_inv
            PWM_ma(kc) = 0;
        else
            PWM_ma(kc) = E_nom;
        end
        if kc >= 3
            y_ma_sim(kc) = (1 / dG_LC1) * (-dG_LC2 * y_ma_sim(kc - 1) - dG_LC3 * y_ma_sim(kc - 2) + ...
                           nG_LC1 * PWM_ma(kc) + nG_LC2 * PWM_ma(kc - 1) + nG_LC3 * PWM_ma(kc - 2));
        end
    end
end

figure;
hold on;
plot(t_deg_sc*1e3, y_ma_calc, 'r--', 'LineWidth', 1.5);
plot(t_deg_sc*1e3, y_ma_sim, 'b', 'LineWidth', 1.1);
xlabel('Tempo (ms)');
ylabel('Tensao de Saida (V)');
title('Resposta ao Degrau em Malha Aberta (Filtro LC): Calculado vs. Simulado');
legend('Calculado (G_{LC}(s))', 'Simulado (PWM + LC)', 'Location', 'best');
grid on;

% --- 7.2 Malha Fechada (Sistema com PID) ---
% Calculado (modelo linear discreto no periodo Ts)
z = tf('z', Ts);
Cz = Kp + Ki * (z / (z - 1)) + Kd * ((z - 1) / z);
Gz_planta_Ts = c2d(Gs_LC * Gs_PB, Ts, 'zoh');
G_mf_calc = feedback(Cz * Gz_planta_Ts, 1);

y_mf_calc = V_degrau * step(G_mf_calc, t_deg_k);

% Simulado (laco completo com PWM, ADC 12 bits, saturacao e anti-windup)
e_d   = zeros(1, N_deg);
uI_d  = zeros(1, N_deg);
ym_d  = zeros(1, N_deg + 1);
y_d   = zeros(1, Nsc_deg);
yng_d = zeros(1, Nsc_deg);
yf_d  = zeros(1, Nsc_deg);
yns_d = zeros(1, Nsc_deg);
PWM_d = zeros(1, Nsc_deg);

for k = 3:N_deg
    e_d(k) = V_degrau - ym_d(k);

    uP_d   = Kp * e_d(k);
    uI_d(k)= uI_d(k - 1) + Ki * e_d(k);
    uD_d   = Kd * (e_d(k) - e_d(k - 1));
    uPID_d = uP_d + uI_d(k) + uD_d;

    if uPID_d > E_nom
        uPID_d  = E_nom;
        uI_d(k) = uI_d(k - 1);
    elseif uPID_d < 0
        uPID_d  = 0;
        uI_d(k) = uI_d(k - 1);
    end

    d_calc_d = (uPID_d / E_nom) * P;
    d_inv_d  = max(0, min(P, P - d_calc_d));

    for cc = 1:P
        kc = (k - 1) * P + cc;
        if cc <= d_inv_d
            PWM_d(kc) = 0;
        else
            PWM_d(kc) = E_nom;
        end

        y_d(kc) = (1 / dG_LC1) * (-dG_LC2 * y_d(kc - 1) - dG_LC3 * y_d(kc - 2) + ...
                  nG_LC1 * PWM_d(kc) + nG_LC2 * PWM_d(kc - 1) + nG_LC3 * PWM_d(kc - 2));

        yng_d(kc) = K * y_d(kc);

        yf_d(kc) = (1 / dG_PB1) * (-dG_PB2 * yf_d(kc - 1) - dG_PB3 * yf_d(kc - 2) + ...
                   nG_PB1 * yng_d(kc) + nG_PB2 * yng_d(kc - 1) + nG_PB3 * yng_d(kc - 2));

        yns_d(kc) = yf_d(kc) + offset;
    end

    v_adc_d   = max(0, min(EAD, yns_d(kc)));
    ymQ_d     = round((v_adc_d / EAD) * Q);
    ym_d(k+1) = (((ymQ_d / Q) * EAD) - offset) / K;
end

% Alinha o tempo da simulacao (o degrau entra em k = 3)
t_sim_alinhado = (0:N_deg-3) * Ts;

figure;
hold on;
plot(t_deg_k*1e3, y_mf_calc, 'r--', 'LineWidth', 1.5);
plot(t_sim_alinhado*1e3, ym_d(3:N_deg), 'b', 'LineWidth', 1.4);
yline(V_degrau, 'k:', 'LineWidth', 1);
xlabel('Tempo (ms)');
ylabel('Tensao Medida y_m (V)');
title('Resposta ao Degrau em Malha Fechada (PID): Calculado vs. Simulado');
legend('Calculado (Modelo Discreto)', 'Simulado (PWM + ADC + Anti-Windup)', 'Referencia (12 V)', 'Location', 'best');
grid on;

% Metricas de desempenho no Command Window
info_calc = stepinfo(y_mf_calc, t_deg_k);
info_sim  = stepinfo(ym_d(3:N_deg), t_sim_alinhado);
fprintf('\n--- Metricas Malha Fechada (Degrau 12 V) ---\n');
fprintf('Calculado -> Sobressinal: %.2f%% | Tempo de acomodacao: %.2f ms\n', info_calc.Overshoot, info_calc.SettlingTime*1e3);
fprintf('Simulado  -> Sobressinal: %.2f%% | Tempo de acomodacao: %.2f ms\n', info_sim.Overshoot, info_sim.SettlingTime*1e3);
%% 7. Respostas ao Degrau: Buck P(s) e CCS K.F(s)
figure;

subplot(2,1,1);
step(Gs_LC);
title('Degrau - Buck P(s)');
grid on;

subplot(2,1,2);
step(K * Gs_PB);
title('Degrau - CCS K.F(s)');
grid on;


%% 6.1 Acao de Controle, Razao Ciclica e PWM
% Figura 7 - Padronizada com o tema escuro das demais figuras

fig7 = figure('Color',[0.16 0.16 0.16], ...
              'Position',[100 50 1200 850], ...
              'InvertHardcopy','off');

% Cores
cor_PID = [0.48 0.18 0.78];
cor_D   = [0.15 0.62 0.56];
cor_PWM = [0.90 0.40 0.30];

% Layout dos tres graficos
tl = tiledlayout(fig7,3,1,...
    'TileSpacing','compact',...
    'Padding','compact');

% Configuracao visual comum dos eixos
cor_fundo = [0.08 0.08 0.08];
cor_texto = [0.90 0.90 0.90];
cor_grade = [0.55 0.55 0.55];

% ---------------------------------------------------------
% 1. Acao de controle PID
% ---------------------------------------------------------
ax1 = nexttile(tl);

plot(tk(3:end)*1e3,uPID(3:end),...
    'Color',cor_PID,'LineWidth',1.8);

ylabel('u_{PID} (V)','Color',cor_texto);
xlim([0 100]);
ylim([0 22]);
grid on;

% ---------------------------------------------------------
% 2. Razao ciclica efetiva
% ---------------------------------------------------------
ax2 = nexttile(tl);

plot(tk(3:end)*1e3,d_real(3:end),...
    'Color',cor_D,'LineWidth',1.8);

ylabel('Razao ciclica (%)','Color',cor_texto);
xlabel('Tempo (ms)','Color',cor_texto);
xlim([0 100]);
ylim([0 105]);
grid on;

% ---------------------------------------------------------
% 3. Detalhamento do sinal PWM - 7,5 kHz
% ---------------------------------------------------------

% Eixo temporal corrigido para o inicio da simulacao em k = 3
tPWM = ((0:Nsc-1)*Tsc - 2*Ts)*1e3;

% Janela de visualizacao
t_inicio = 30;
t_fim = 30.6;

idx_PWM = (tPWM >= t_inicio) & (tPWM <= t_fim);

ax3 = nexttile(tl);

stairs(tPWM(idx_PWM),PWM(idx_PWM),...
    'Color',cor_PWM,'LineWidth',1.8);

ylabel('PWM (V)','Color',cor_texto);
xlabel('Tempo -- detalhe do chaveamento em f_s = 7,5 kHz (ms)',...
    'Color',cor_texto);

xlim([t_inicio t_fim]);
ylim([-2 27]);
grid on;

% ---------------------------------------------------------
% Padronizacao visual dos tres eixos
% ---------------------------------------------------------

for ax = [ax1 ax2 ax3]

    set(ax,...
        'Color',cor_fundo,...
        'XColor',cor_texto,...
        'YColor',cor_texto,...
        'GridColor',cor_grade,...
        'GridAlpha',0.30,...
        'FontSize',11,...
        'LineWidth',1.0,...
        'Box','on');

end

% Titulo geral
sgtitle(tl,...
    'Acao de Controle, Razao Ciclica e Sinal PWM (Simulacao em MATLAB)',...
    'Color',cor_texto,...
    'FontSize',15,...
    'FontWeight','bold');

% Mantem fundo escuro na exportacao
set(fig7,'InvertHardcopy','off');
