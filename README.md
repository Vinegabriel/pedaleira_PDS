# Pedaleira Digital de Guitarra Baseada em ESP32

Projeto desenvolvido para a disciplina de **Processamento Digital de Sinais (PDS)** — Departamento de Engenharia de Computação, **UTFPR Campus Apucarana**.

## Visão Geral
Prototipação e validação experimental de uma pedaleira digital autônoma em tempo real ($f_s = 12{,}5\text{ kHz}$) baseada no microcontrolador **ESP32**, combinando condicionamento analógico com amplificador operacional **MCP602** ($V_{\text{bias}} = 1{,}80\text{ V}$) e saída de áudio de alta fidelidade via barramento I2S com o conversor **PCM5102A**.

### Funcionalidades Implementadas
* **Condicionamento e Filtragem:** Bloqueio digital de nível DC, filtro IIR *Notch* sintonizado em $60\text{ Hz}$ ($-17{,}5\text{ dB}$ na fundamental) e *Noise Gate* adaptativo.
* **Efeitos em Tempo Real:** Modo linear (*Clean*), saturação não linear (*Distortion / Overdrive*) e reverberação (*Reverb*).
* **Afinador Cromático:** Estimação de frequência fundamental ($f_0$) por autocorrelação com exibição em display OLED I2C.
* **Telemetria Serial:** Captura de janelas brutas de entrada e saída para análise espectral (FFT) e tempo-frequência (STFT) no MATLAB.

## Estrutura do Repositório
* [`Arquivos_txt/`](./Arquivos_txt) — Capturas seriais experimentais coletadas no ESP32 (`clean_in`, `clean_out`, `dist_in`, `dist_out`, `notch_off`, `notch_on` e `longo_dist`).
* [`Códigos/`](./Códigos) — Código-fonte embarcado do ESP32 (Arduino IDE) e scripts de processamento e geração de figuras no MATLAB.
* [`Imagens/`](./Imagens) — Foto da montagem física em protoboard, gráficos no domínio do tempo/frequência e espectrograma.
* [`Projeto_PDS.pdf`](./Projeto_PDS.pdf) — Artigo técnico completo com fundamentação teórica, arquitetura de hardware/firmware e resultados experimentais.

## 📄 Licença
Você pode usar, modificar e distribuir este projeto. [MIT License](./LICENSE)

## Desenvolvedores

| [<img loading="lazy" src="https://avatars.githubusercontent.com/u/188865867?v=4" width=115><br><sub>Felipe Rochoel</sub>](https://github.com/rochoel-felipe) |  [<img loading="lazy" src="https://avatars.githubusercontent.com/u/188619435?v=4" width=115><br><sub>Vinicius Gabriel</sub>](https://github.com/Vinegabriel) |
:---: | :---: |
