clear; clc; close all;
cd(fileparts(mfilename('fullpath'))); % Garante leitura na pasta do script

fs = 12500; % Taxa de amostragem do firmware (12,5 kHz)

%% 1. Carregamento das 7 capturas seriais
clean_in   = ler_captura_serial('clean_in.txt');
clean_out  = ler_captura_serial('clean_out.txt');
dist_in    = ler_captura_serial('dist_in.txt');
dist_out   = ler_captura_serial('dist_out.txt');
longo_dist = ler_captura_serial('longo_dist.txt');
notch_off  = ler_captura_serial('notch_off.txt');
notch_on   = ler_captura_serial('notch_on.txt');

% Parametros comuns da FFT para janelas de 2048 amostras
N = length(notch_off);
win = 0.5 * (1 - cos(2*pi*(0:N-1)'/(N-1)));
freqs = (0:floor(N/2)) * (fs / N);

%% =========================================================================
%  FIGURA 1: Filtro Notch 60 Hz (notch_off vs notch_on)
%  =========================================================================
fig1 = criar_figura_clara([80, 100, 900, 650]);

t_ms = (0:length(notch_off)-1) / fs * 1000;

ax1 = subplot(2, 1, 1);
plot(t_ms, notch_off, 'Color', [0.85 0.37 0.01], 'LineWidth', 0.9); hold on;
plot(t_ms, notch_on,  'Color', [0.11 0.62 0.47], 'LineWidth', 1.1);
xlim([0 max(t_ms)]);
title('A) Comparacao no Dominio do Tempo (163,8 ms) — Ruido Residual em Repouso');
xlabel('Tempo (ms)');
ylabel('Amplitude Digital (contagens)');
lgd1 = legend('Notch Desligado (RMS = 62,3 | Vpp = 2055)', ...
              'Notch Ligado (RMS = 14,8 | Vpp = 503 | -12,5 dB)', 'Location', 'northwest');
estilizar_eixo_claro(ax1, lgd1);

spec_off = abs(fft((notch_off - mean(notch_off)) .* win)) * 2 / sum(win);
spec_on  = abs(fft((notch_on  - mean(notch_on))  .* win)) * 2 / sum(win);
db_off = 20 * log10(max(spec_off(1:length(freqs)), 1e-3));
db_on  = 20 * log10(max(spec_on(1:length(freqs)),  1e-3));

ax2 = subplot(2, 1, 2);
plot(freqs, db_off, 'Color', [0.85 0.37 0.01], 'LineWidth', 1.2); hold on;
plot(freqs, db_on,  'Color', [0.11 0.62 0.47], 'LineWidth', 1.3);
for h = [60 120 180 240 300]
    xline(h, ':', 'Color', [0.45 0.45 0.45], 'LineWidth', 0.9);
end
xlim([0 450]);
ylim([-35 22]);
title('B) Espectro de Frequencia (0-450 Hz) — Atenuacao da Rede Eletrica e Harmonicos');
xlabel('Frequencia (Hz)');
ylabel('Magnitude (dB rel. 1 contagem)');
lgd2 = legend('Notch Desligado', 'Notch Ligado', 'Location', 'northeast');
estilizar_eixo_claro(ax2, lgd2);

print(fig1, 'fig1_filtro_notch_60hz', '-dpng', '-r300');

%% =========================================================================
%  FIGURA 2: Estagio de Distorcao (dist_in vs dist_out)
%  =========================================================================
fig2 = criar_figura_clara([110, 80, 900, 650]);

t_ms2 = (0:length(dist_in)-1) / fs * 1000;
dist_in_ac  = dist_in  - mean(dist_in);
dist_out_ac = dist_out - mean(dist_out);

ax1 = subplot(2, 1, 1);
plot(t_ms2, dist_out_ac,    'Color', [0.46 0.44 0.70], 'LineWidth', 1.2); hold on;
plot(t_ms2, dist_in_ac * 5, '--', 'Color', [0.91 0.16 0.54], 'LineWidth', 1.1);
yline(0, 'k-', 'Alpha', 0.35);
xlim([0 30]);
title('A) Forma de Onda — Entrada Pre-Amplificada vs. Saida com Distorcao (Drv = 7,6x)');
xlabel('Tempo (ms)');
ylabel('Amplitude AC (contagens)');
lgd1 = legend('Saida Distorcida (RMS = 586,0 | Pico = -3139 / +1966)', ...
              'Entrada AC x5 (escala visual; RMS real = 43,6)', 'Location', 'northeast');
estilizar_eixo_claro(ax1, lgd1);

spec_din  = abs(fft(dist_in_ac  .* win)) * 2 / sum(win);
spec_dout = abs(fft(dist_out_ac .* win)) * 2 / sum(win);
db_din  = 20 * log10(max(spec_din(1:length(freqs)),  1e-3));
db_dout = 20 * log10(max(spec_dout(1:length(freqs)), 1e-3));

ax2 = subplot(2, 1, 2);
plot(freqs, db_dout, 'Color', [0.46 0.44 0.70], 'LineWidth', 1.1); hold on;
plot(freqs, db_din,  'Color', [0.91 0.16 0.54], 'LineWidth', 1.0);
xlim([0 3500]);
ylim([-20 60]);
title('B) Enriquecimento Harmonico no Espectro (0-3,5 kHz)');
xlabel('Frequencia (Hz)');
ylabel('Magnitude (dB rel. 1 contagem)');
lgd2 = legend('Saida Distorcida (dist\_out)', 'Entrada ADC (dist\_in)', 'Location', 'northeast');
estilizar_eixo_claro(ax2, lgd2);

print(fig2, 'fig2_estagio_distorcao', '-dpng', '-r300');

%% =========================================================================
%  FIGURA 3: Captura Longa (1,5 s) e Espectrograma (longo_dist.txt)
%  =========================================================================
fig3 = criar_figura_clara([140, 60, 900, 680]);

t_s = (0:length(longo_dist)-1) / fs;

ax1 = subplot(2, 1, 1);
plot(t_s, longo_dist, 'Color', [0.17 0.36 0.56], 'LineWidth', 0.6); hold on;
xline(0.205, '--', 'Color', [0.85 0.37 0.01], 'LineWidth', 1.2);
xlim([0 1.5]);
title('A) Captura Continua de 1,5 s (18.750 amostras) — Ataque e Sustentacao Comprimida');
xlabel('Tempo (s)');
ylabel('Amplitude de Saida (contagens)');
lgd1 = legend('Sinal de Saida (longo\_dist)', 'Ataque Corda E2 (~82,2 Hz)', 'Location', 'northeast');
estilizar_eixo_claro(ax1, lgd1);

nfft = 1024;
hop  = 256;
win_stft = 0.5 * (1 - cos(2*pi*(0:nfft-1)'/(nfft-1)));

num_quadros = floor((length(longo_dist) - nfft) / hop) + 1;
Sxx_db = zeros(nfft/2 + 1, num_quadros);
t_stft = zeros(1, num_quadros);

for k = 1:num_quadros
    ini = (k - 1) * hop + 1;
    trecho = longo_dist(ini : ini + nfft - 1) .* win_stft;
    mag = abs(fft(trecho)) / sum(win_stft);
    mag = mag(1 : nfft/2 + 1);
    mag(2:end-1) = 2 * mag(2:end-1);
    Sxx_db(:, k) = 20 * log10(max(mag, 1e-3));
    t_stft(k) = (ini + nfft/2 - 1) / fs;
end
f_stft = (0 : nfft/2) * (fs / nfft);

ax2 = subplot(2, 1, 2);
imagesc(t_stft, f_stft, Sxx_db);
axis xy;
colormap(ax2, hot);
clim([5 58]);
cb = colorbar;
cb.Color = 'k';
cb.Label.String = 'Magnitude Espectral (dB)';
cb.Label.Color = 'k';
xlim([0 1.5]);
ylim([0 2000]);
title('B) Espectrograma Tempo-Frequencia (0-2,0 kHz) — Fundamental E2 (82 Hz) e Harmonicos');
xlabel('Tempo (s)');
ylabel('Frequencia (Hz)');
estilizar_eixo_claro(ax2, []);

print(fig3, 'fig3_captura_longa_espectrograma', '-dpng', '-r300');

%% =========================================================================
%  FIGURA 4: Modo Clean Linear (clean_in vs clean_out)
%  =========================================================================
fig4 = criar_figura_clara([170, 40, 900, 650]);

t_ms4 = (0:length(clean_in)-1) / fs * 1000;
clean_in_ac  = clean_in  - mean(clean_in);
clean_out_ac = clean_out - mean(clean_out);

ax1 = subplot(2, 1, 1);
plot(t_ms4, clean_out_ac, 'Color', [0.00 0.45 0.74], 'LineWidth', 1.1); hold on;
plot(t_ms4, clean_in_ac,  'Color', [0.85 0.55 0.05], 'LineWidth', 1.0);
yline(0, 'k-', 'Alpha', 0.35);
xlim([0 30]);
ylim([-1350 1700]);
title('A) Modo Clean — Amplificacao Linear sem Ceifamento (Corda E4 ~ 329 Hz)');
xlabel('Tempo (ms)');
ylabel('Amplitude AC (contagens)');
lgd1 = legend('Saida Clean (RMS = 158,5 | Vpp = 2786)', ...
              'Entrada ADC (RMS = 51,7 | Vpp = 764)', 'Location', 'northeast');
estilizar_eixo_claro(ax1, lgd1);

spec_cin  = abs(fft(clean_in_ac  .* win)) * 2 / sum(win);
spec_cout = abs(fft(clean_out_ac .* win)) * 2 / sum(win);
db_cin  = 20 * log10(max(spec_cin(1:length(freqs)),  1e-3));
db_cout = 20 * log10(max(spec_cout(1:length(freqs)), 1e-3));

ax2 = subplot(2, 1, 2);
plot(freqs, db_cout, 'Color', [0.00 0.45 0.74], 'LineWidth', 1.1); hold on;
plot(freqs, db_cin,  'Color', [0.85 0.55 0.05], 'LineWidth', 1.0);
xline(329.6, ':', 'Color', [0.35 0.35 0.35], 'LineWidth', 1.0);
xlim([0 3500]);
ylim([-20 45]);
title('B) Espectro no Modo Clean (0-3,5 kHz) — Preservacao da Fundamental E4');
xlabel('Frequencia (Hz)');
ylabel('Magnitude (dB rel. 1 contagem)');
lgd2 = legend('Saida Clean (clean\_out)', 'Entrada ADC (clean\_in)', 'Fundamental E4 (329,6 Hz)', 'Location', 'northeast');
estilizar_eixo_claro(ax2, lgd2);

print(fig4, 'fig4_modo_clean', '-dpng', '-r300');
fprintf('\nConcluido! As 4 imagens com fundo branco foram gravadas na pasta.\n');

%% =========================================================================
%  FUNCOES AUXILIARES
%  =========================================================================
function fig = criar_figura_clara(pos)
    fig = figure('Color', 'w', 'Position', pos, 'InvertHardcopy', 'off');
    try
        set(fig, 'Theme', 'light');
    catch
    end
end

function estilizar_eixo_claro(ax, lgd)
    grid(ax, 'on');
    set(ax, 'Color', 'w', 'XColor', 'k', 'YColor', 'k', ...
            'GridColor', [0.78 0.78 0.78], 'GridAlpha', 0.7);
    ax.Title.Color = 'k';
    if ~isempty(lgd)
        set(lgd, 'Color', 'w', 'TextColor', 'k', 'EdgeColor', [0.7 0.7 0.7]);
    end
end

function sinal = ler_captura_serial(nome_arquivo)
    if ~isfile(nome_arquivo)
        alt_nome = strrep(nome_arquivo, '.txt', '_2.txt');
        if isfile(alt_nome)
            nome_arquivo = alt_nome;
        else
            error('Arquivo nao encontrado na pasta atual: %s', nome_arquivo);
        end
    end

    fid = fopen(nome_arquivo, 'r');
    sinal = [];
    lendo_dados = false;

    while ~feof(fid)
        linha = strtrim(fgetl(fid));
        if isempty(linha)
            continue;
        end
        if startsWith(linha, '#INICIO')
            lendo_dados = true;
            continue;
        end
        if lendo_dados
            if contains(linha, '#FIM')
                antes_fim = extractBefore(linha, '#FIM');
                if ~isempty(strtrim(antes_fim))
                    vals = str2double(strsplit(antes_fim, ','));
                    sinal = [sinal; vals(~isnan(vals))']; %#ok<AGROW>
                end
                break;
            else
                vals = str2double(strsplit(linha, ','));
                sinal = [sinal; vals(~isnan(vals))']; %#ok<AGROW>
            end
        end
    end
    fclose(fid);
end