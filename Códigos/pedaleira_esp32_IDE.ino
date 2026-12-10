// =====================================================================
// PEDALEIRA ESP32 + MCP602 + PCM5102A - FIRMWARE FINAL REVISADO (v4)
// Novidades da v4 (Gate Dual: Clean Organico vs Distortion Firme):
//  - Clean: Expander suave com Hold longo (450 ms), release lento (~0,8 s)
//    e piso minimo de 15% (-16 dB) para preservar sustain sem corte seco
//  - Distortion: Gate firme com Hold de 144 ms, release rapido e piso 0%
//    + zona morta pre-distorcao (12) + simulador de caixa (ALFA_DIST 0.62)
// Recursos mantidos das versoes anteriores:
//  - Noise Gate calibrado acima do pico de ruido (evita disparo falso)
//  - Filtro Notch 60 Hz (rede eletrica BR) + Passa-Altas 65 Hz no Clean
//  - Correcao de crosstalk do ADC ao ler potenciometros (elimina tic 24Hz)
//  - OLED com atualizacao inteligente (so envia I2C quando algo muda)
//  - Mesma pinagem fisica (Afinador D18/D19 + RGB D5/D17/D16 + I2S + OLED)
// Bibliotecas: "Adafruit SSD1306" e "Adafruit GFX Library"
// Placa: ESP32 Dev Module | Arduino-ESP32 3.x | Monitor Serial 115200
// =====================================================================
#include <ESP_I2S.h>
#include <WiFi.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <math.h>

// ---------- PINOS (MESMA PINAGEM DO CIRCUITO MONTADO) ----------
#define PINO_AUDIO_IN   34    // saida do MCP602 (via Rf 1k)
#define PINO_POT_VOL    35    // potenciometro 1: volume geral
#define PINO_POT_DRIVE  33    // potenciometro 2: drive da distorcao
#define LED_VERMELHO    18    // afinador: fora do tom (mantido)
#define LED_VERDE       19    // afinador: afinado (mantido)
// I2S (PCM5102A): BCK = 26, LCK (WS) = 25, DIN = 27
#define PINO_BOTAO      21    // botao: toque = clean/dist | segurar = mute afinador

// LED RGB (substitui o antigo LED unico de efeito no pino 5)
#define LED_RGB_R       5     // perna Vermelha (com resistor 220-330 ohms)
#define LED_RGB_G       17    // perna Verde    (com resistor 220-330 ohms)
#define LED_RGB_B       16    // perna Azul     (com resistor 220-330 ohms)
// Mude para true se o seu LED RGB for ANODO COMUM (perna maior no +3V3)
#define RGB_ANODO_COMUM false

#define OLED_SDA        23
#define OLED_SCL        22
Adafruit_SSD1306 display(128, 64, &Wire, -1);
bool oledOk = false;

// ---------- PARAMETROS DE AUDIO ----------
#define FS_HZ             12500
#define OVERSAMPLE_MAX    4
#define GANHO_LIMPO       6.0f    // ganho digital do Clean (MCP602 ja da ~3,2x)
#define VOL_MAX           0.85f
#define LIMITE_SAIDA      26000
#define ALFA_LIMPO        0.88f   // passa-baixas suave no Clean (preserva agudos)
#define ALFA_HP_CLEAN     0.0316f // passa-altas ~65 Hz (corta sub-graves e ronco < 65 Hz)
#define N_JANELA          2048    // ~164 ms: 13 periodos da corda Mi grave (82,4 Hz)
#define LAG_MAX           200
#define LIMIAR_RMS_MV     18.0f
#define CONF_MIN          0.48f
#define TOL_CENTS         5.0f
#define BLOCO             64
#define TAM_RING          4096

// ---------- NOISE GATE SEPARADO (CLEAN SUAVE vs DISTORTION FIRME) ----------
// 0 = calibra sozinho no boot (deixe o volume da guitarra no maximo e abafe as cordas)
#define GATE_MANUAL_ABRE    0.0f
#define GATE_MANUAL_FECHA   0.0f
#define GATE_ATAQUE         0.012f   // abre rapido na palhetada (~7 ms)

// Modo Distortion: fechamento firme ate 0% (silencio real para cortar chiado do drive)
#define GATE_HOLD_DIST      1800     // ~144 ms
#define GATE_RELEASE_DIST   0.00035f // fecha relativamente rapido
#define GATE_PISO_DIST      0.0f     // 0% (silencio total no repouso)

// Modo Clean: sustain longo + fade-out lento sem zerar totalmente (expander suave)
#define GATE_HOLD_CLEAN     5625     // ~450 ms segurando a nota antes de comecar a baixar
#define GATE_RELEASE_CLEAN  0.00010f // decaimento bem lento (~0,8 s de constante de tempo)
#define GATE_PISO_CLEAN     0.15f    // 15% (-16 dB): reduz ruido sem "matar" o som

// ---------- DISTORCAO PROGRESSIVA ANTI-CHIADO ----------
#define DRIVE_MIN         0.6f    // crunch leve com pot no minimo
#define DRIVE_MAX         10.0f   // saturacao encorpada com pot no maximo
#define PRE_NORM          750.0f  // normalizacao ajustada ao nivel real do MCP602
#define NIVEL_DIST        8500.0f // nivel base de saida (compensado pelo drive)
#define ALFA_DIST         0.62f   // simulador de caixa: corta "fritura" > ~2,2 kHz mantendo corpo
#define ALFA_HP_GRAVE     0.068f  // passa-altas pre-distorcao (~140 Hz, evita grave embolado)
#define PISO_DIST         12.0f   // zona morta suave pre-distorcao (atenua ruido interno do ADC)

// ---------- FILTRO NOTCH 60 HZ (ZUMBIDO DE REDE ELETRICA BRASIL) ----------
// Q=10 @ 12500 Hz: corta >30 dB em 60 Hz e apenas -0,1 dB na corda Mi grave (82,4 Hz)
volatile bool ativarNotch60 = true;
const float N60_B0 =  0.9984927f;
const float N60_B1 = -1.9960755f;
const float N60_B2 =  0.9984927f;
const float N60_A1 = -1.9960755f;
const float N60_A2 =  0.9969854f;

I2SClass i2s;
hw_timer_t *timerAmostra = nullptr;
TaskHandle_t hAudio = nullptr;

volatile int16_t  ring[TAM_RING];      // entrada (contagens do ADC)
volatile int16_t  outRing[TAM_RING];   // saida enviada ao DAC (para validacao)
volatile uint32_t idxEscrita = 0;
volatile float    volAlvo = 0.0f;
volatile float    envMon = 0.0f;
volatile float    dcAtualMon = 2048.0f;
volatile uint32_t perdidas = 0;
volatile uint32_t clipCont = 0;
volatile float    gateAbre = 100.0f, gateFecha = 55.0f;
volatile float    ruidoMedio = 0.0f, ruidoPico = 0.0f;
volatile bool     calibrando = true, gateNovo = false, recalGate = false;
volatile float    driveAlvo = DRIVE_MIN;
volatile float    drivePctMon = 0.0f;
volatile bool     modoDistorcao = false;
volatile bool     modoAfinadorMute = false;
volatile float    uiFreq = 0.0f, uiCents = 0.0f;
volatile int      uiNotaIdx = -1, uiOitava = 0;
volatile bool     uiNotaEstavel = false;
#define N_LONGO 18750  // 1,5 s @ 12500 Hz
int16_t bufLongo[N_LONGO];
volatile bool gravandoLongo = false, longoPronto = false;
volatile uint32_t idxLongo = 0;

int   oversample = 1;
float mvPorCont = 0.805f;
float dcInicial = 2048.0f;
const char* NOTAS[12] = {"C","C#","D","D#","E","F","F#","G","G#","A","A#","B"};

void ARDUINO_ISR_ATTR onTimer() {
  BaseType_t acordou = pdFALSE;
  vTaskNotifyGiveFromISR(hAudio, &acordou);
  portYIELD_FROM_ISR(acordou);
}

// =====================================================================
// CONTROLE DO LED RGB (cor por efeito / estado)
// =====================================================================
void setCorRGB(bool r, bool g, bool b) {
  if (RGB_ANODO_COMUM) {
    digitalWrite(LED_RGB_R, !r);
    digitalWrite(LED_RGB_G, !g);
    digitalWrite(LED_RGB_B, !b);
  } else {
    digitalWrite(LED_RGB_R, r);
    digitalWrite(LED_RGB_G, g);
    digitalWrite(LED_RGB_B, b);
  }
}

void atualizarLedRGB() {
  if (calibrando) {
    setCorRGB(true, true, true);     // Branco: calibrando noise gate
  } else if (modoAfinadorMute) {
    setCorRGB(true, true, false);    // Amarelo: modo afinador (mute)
  } else if (modoDistorcao) {
    setCorRGB(true, false, false);   // Vermelho: efeito Distortion / Overdrive
  } else {
    setCorRGB(false, false, true);   // Azul: efeito Clean
  }
}

// =====================================================================
// TAREFA DE AUDIO (nucleo 1): unica que usa o ADC1
// =====================================================================
void tarefaAudio(void *) {
  int16_t bloco[BLOCO * 2];
  int k = 0, contPots = 0, raw = (int)dcInicial;
  float dc = dcInicial, volume = 0.0f, env = 0.0f, gate = 0.0f;
  float lp1 = 0.0f, lp2 = 0.0f, hpClean = 0.0f;
  float n60_x1 = 0.0f, n60_x2 = 0.0f, n60_y1 = 0.0f, n60_y2 = 0.0f;
  uint32_t nCal = 0, nAmostrasCal = 0, holdRestante = 0;
  float somaCal = 0.0f, picoCal = 0.0f;
  float drive = DRIVE_MIN, hpGrave = 0.0f, dcSaida = 0.0f;
  float prevHp = 0.0f, lpOs = 0.0f, muteGanho = 1.0f;
  float potVolFilt = 0.0f, potDrvFilt = 0.0f;
  uint8_t vezPot = 0;
  bool pulouAmostra = false, gateAbertoEstado = false;

  for (;;) {
    uint32_t n = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    if (n > 1 && !pulouAmostra) perdidas = perdidas + (n - 1);
    pulouAmostra = false;

    if (recalGate) {
      recalGate = false; calibrando = true;
      nCal = 0; nAmostrasCal = 0; somaCal = 0.0f; picoCal = 0.0f;
      gateAbertoEstado = false; holdRestante = 0;
    }

    // a cada 1024 amostras (~82 ms) le 1 potenciometro + descarta carga do S&H no canal de audio
    if (++contPots >= 1024) {
      contPots = 0;
      if (vezPot == 0) {
        analogRead(PINO_POT_VOL);                 // estabiliza mux no pot de volume
        float vNorm = analogRead(PINO_POT_VOL) / 4095.0f;
        potVolFilt += 0.35f * (vNorm - potVolFilt);
        volAlvo = potVolFilt * VOL_MAX;
      } else {
        analogRead(PINO_POT_DRIVE);               // estabiliza mux no pot de drive
        float pNorm = analogRead(PINO_POT_DRIVE) / 4095.0f;
        potDrvFilt += 0.35f * (pNorm - potDrvFilt);
        drivePctMon = potDrvFilt * 100.0f;
        driveAlvo = DRIVE_MIN + (potDrvFilt * potDrvFilt) * (DRIVE_MAX - DRIVE_MIN);
      }
      analogRead(PINO_AUDIO_IN);                  // descarrega o capacitor S&H de volta para o audio!
      vezPot ^= 1;
      pulouAmostra = true;                        // mantem a amostra anterior sem estalo
    } else {
      int soma = 0;
      for (int j = 0; j < oversample; j++) soma += analogRead(PINO_AUDIO_IN);
      raw = soma / oversample;
    }
    if (raw >= 4090 || raw <= 5) clipCont = clipCont + 1;

    // 1. remove o nivel DC (~1,65 V)
    float a = (float)raw - dc;
    dc += a * 0.001f;
    dcAtualMon = dc;

    // 2. filtro Notch 60 Hz (remove zumbido de rede eletrica)
    float aLimpo = a;
    if (ativarNotch60) {
      float y = N60_B0 * a + N60_B1 * n60_x1 + N60_B2 * n60_x2
                           - N60_A1 * n60_y1 - N60_A2 * n60_y2;
      n60_x2 = n60_x1; n60_x1 = a;
      n60_y2 = n60_y1; n60_y1 = y;
      aLimpo = y;
    }

    // 3. passa-altas ~65 Hz (remove sub-graves e ronco mecanico abaixo do Mi grave)
    hpClean += ALFA_HP_CLEAN * (aLimpo - hpClean);
    float aAudio = aLimpo - hpClean;

    // 4. envoltoria e Noise Gate Dual (Clean suave com piso 15% vs Distortion firme ate 0%)
    float aa = fabsf(aAudio);
    env += (aa - env) * (aa > env ? 0.05f : 0.0008f);
    envMon = env;

    if (calibrando) {                             // calibracao do gate: 2 s com cordas abafadas
      nCal++;
      if (nCal > (uint32_t)(FS_HZ / 2)) {         // ignora o 1o meio segundo
        somaCal += env; nAmostrasCal++;
        if (env > picoCal) picoCal = env;
      }
      if (nCal >= (uint32_t)(2 * FS_HZ)) {
        ruidoMedio = somaCal / (float)nAmostrasCal;
        ruidoPico = picoCal;
        // calibra acima do pico de ruido para impedir disparos falsos no silencio
        float ab = fmaxf(1.8f * ruidoMedio, fmaxf(1.15f * ruidoPico, 28.0f));
        gateAbre  = (GATE_MANUAL_ABRE  > 0.0f) ? GATE_MANUAL_ABRE  : ab;
        gateFecha = (GATE_MANUAL_FECHA > 0.0f) ? GATE_MANUAL_FECHA : 0.60f * ab;
        calibrando = false;
        gateNovo = true;
      }
    }

    uint32_t holdAtual = modoDistorcao ? GATE_HOLD_DIST : GATE_HOLD_CLEAN;
    float limiarFecha  = modoDistorcao ? gateFecha      : (0.75f * gateFecha);

    if (calibrando) {
      gateAbertoEstado = false;
      holdRestante = 0;
    } else if (!gateAbertoEstado) {
      if (env > gateAbre) {
        gateAbertoEstado = true;
        holdRestante = holdAtual;
      }
    } else {
      if (env > limiarFecha) {
        holdRestante = holdAtual;                 // nota ainda soando: renova o hold
      } else if (holdRestante > 0) {
        if (holdRestante > holdAtual) holdRestante = holdAtual;
        holdRestante--;                           // segura aberto durante o sustain
      } else {
        gateAbertoEstado = false;                 // acabou o hold: inicia fade-out suave
      }
    }

    float pisoGate    = calibrando ? 0.0f : (modoDistorcao ? GATE_PISO_DIST : GATE_PISO_CLEAN);
    float releaseGate = modoDistorcao ? GATE_RELEASE_DIST : GATE_RELEASE_CLEAN;
    float alvoGate    = gateAbertoEstado ? 1.0f : pisoGate;
    gate += (alvoGate - gate) * (alvoGate > gate ? GATE_ATAQUE : releaseGate);
    volume += (volAlvo - volume) * 0.0004f;

    // 5. efeito (Clean ou Distortion com pre-gate + zona morta anti-chiado)
    float sinalProc, alfa;
    drive += (driveAlvo - drive) * 0.0005f;
    if (modoDistorcao) {
      float entradaDist = aAudio * gate;
      // zona morta suave: impede o ruido interno de ~10 contagens do ADC de ser saturado
      if (fabsf(entradaDist) < PISO_DIST) entradaDist *= 0.25f;

      hpGrave += ALFA_HP_GRAVE * (entradaDist - hpGrave);
      float curHp = entradaDist - hpGrave;
      float midHp = 0.5f * (prevHp + curHp);      // amostra intermediaria (2x = 25 kHz)
      prevHp = curHp;

      float x1 = (midHp / PRE_NORM) * drive;
      float y1 = tanhf(x1 + 0.12f) - 0.11943f;
      lpOs += 0.72f * (y1 - lpOs);

      float x2 = (curHp / PRE_NORM) * drive;
      float y2 = tanhf(x2 + 0.12f) - 0.11943f;
      lpOs += 0.72f * (y2 - lpOs);

      dcSaida += 0.002f * (lpOs - dcSaida);
      float compVol = 1.0f / (1.0f + 0.08f * drive);
      sinalProc = (lpOs - dcSaida) * NIVEL_DIST * compVol;
      alfa = ALFA_DIST;
    } else {
      prevHp = aAudio;
      sinalProc = aAudio * GANHO_LIMPO;
      alfa = ALFA_LIMPO;
    }

    // 6. passa-baixas de 2 polos (simulador de caixa no modo distorcao)
    lp1 += alfa * (sinalProc - lp1);
    lp2 += alfa * (lp1 - lp2);

    // rampa suave no mute (~15 ms) para evitar estalo ao segurar o botao
    float alvoMute = modoAfinadorMute ? 0.0f : 1.0f;
    muteGanho += (alvoMute - muteGanho) * 0.005f;

    float s = lp2 * volume * gate * muteGanho;
    if (s > LIMITE_SAIDA) s = LIMITE_SAIDA;
    if (s < -LIMITE_SAIDA) s = -LIMITE_SAIDA;

    // grava ambos os buffers antes de avancar idxEscrita (evita race condition)
    uint32_t pos = idxEscrita & (TAM_RING - 1);
    ring[pos] = (int16_t)raw;
    outRing[pos] = (int16_t)s;
    if (gravandoLongo) {
  bufLongo[idxLongo++] = (int16_t)s;
  if (idxLongo >= N_LONGO) {
    gravandoLongo = false;
    longoPronto = true;
  }
}
    idxEscrita = idxEscrita + 1;

    bloco[2 * k] = bloco[2 * k + 1] = (int16_t)s;
    if (++k == BLOCO) {
      i2s.write((uint8_t*)bloco, sizeof(bloco));
      k = 0;
    }
  }
}

void despejar(volatile int16_t *buf, const char *nome) {
  uint32_t fim = idxEscrita;
  Serial.printf("#INICIO %s fs=%d n=%d\n", nome, FS_HZ, N_JANELA);
  for (int i = 0; i < N_JANELA; i++) {
    Serial.print((int)buf[(fim - N_JANELA + i) & (TAM_RING - 1)]);
    Serial.print((i % 16 == 15) ? '\n' : ',');
  }
  Serial.println("#FIM");
}

// =====================================================================
// DISPLAY OLED COM ATUALIZACAO INTELIGENTE (REDUZ RUIDO DO I2C/CHARGE-PUMP)
// =====================================================================
void atualizarOLED() {
  if (!oledOk) return;
  static int ultModo = -1, ultNota = -2, ultOit = -2, ultCents = -999, ultDrv = -1, ultVol = -1;
  static bool ultEstavel = false;

  int modoAtual = modoAfinadorMute ? 2 : (modoDistorcao ? 1 : 0);
  int centsInt = (int)lroundf(uiCents);
  int drvPct = (int)lroundf(drivePctMon);
  int volPct = (int)lroundf((volAlvo / VOL_MAX) * 100.0f);

  // So redesenha e envia trafego I2C se houver mudanca real (>=2% nos pots ou nota/modo)
  bool mudou = (modoAtual != ultModo) || (uiNotaEstavel != ultEstavel) ||
               (abs(drvPct - ultDrv) >= 2) || (abs(volPct - ultVol) >= 2) ||
               (uiNotaEstavel && (uiNotaIdx != ultNota || uiOitava != ultOit || abs(centsInt - ultCents) >= 1));
  if (!mudou) return;

  ultModo = modoAtual; ultEstavel = uiNotaEstavel;
  ultNota = uiNotaIdx; ultOit = uiOitava; ultCents = centsInt;
  ultDrv = drvPct; ultVol = volPct;

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);
  if (modoAfinadorMute)    display.print("MODO: AFINADOR (MUTE)");
  else if (modoDistorcao)  display.print("EFEITO: DISTORTION");
  else                     display.print("EFEITO: CLEAN");
  display.drawLine(0, 10, 127, 10, SSD1306_WHITE);

  if (uiNotaEstavel && uiNotaIdx >= 0) {
    display.setTextSize(3);
    display.setCursor(4, 16);
    display.printf("%s%d", NOTAS[uiNotaIdx], uiOitava);
    display.setTextSize(1);
    display.setCursor(74, 18);
    display.printf("%.1fHz", uiFreq);
    display.setCursor(74, 30);
    display.printf("%+.0f cent", uiCents);
    display.drawRect(14, 43, 100, 7, SSD1306_WHITE);
    display.drawFastVLine(64, 41, 11, SSD1306_WHITE);
    int posX = constrain(64 + (int)lroundf((uiCents / 25.0f) * 46.0f), 16, 110);
    display.fillRect(posX - 2, 44, 5, 5, SSD1306_WHITE);
  } else {
    display.setTextSize(2);
    display.setCursor(10, 22);
    if (modoAfinadorMute)      display.print(" AFINADOR");
    else if (modoDistorcao)    display.print("OVERDRIVE");
    else                       display.print("  CLEAN  ");
  }

  display.drawLine(0, 53, 127, 53, SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 56);
  display.printf("DRV:%3d%%   VOL:%3d%%", drvPct, volPct);
  display.display();
}

// =====================================================================
// TAREFA DE ANALISE (nucleo 0): afinador, LEDs, LED RGB, botao, OLED
// =====================================================================
void tarefaAnalise(void *) {
  static int16_t x[N_JANELA];
  static float r[LAG_MAX + 2];
  static float hist[5];
  static int nh = 0, semPitch = 0;
  static uint32_t ultimoClip = 0, ultimoPerd = 0;
  bool estadoBotaoAnt = HIGH;
  uint32_t tempoPressionado = 0;
  bool segurouTratado = false;

  for (;;) {
    for (int passo = 0; passo < 9; passo++) {     // le o botao a cada 20 ms
      bool leitura = digitalRead(PINO_BOTAO);
      if (leitura == LOW && estadoBotaoAnt == HIGH) {
        tempoPressionado = millis();
        segurouTratado = false;
      } else if (leitura == LOW && !segurouTratado && (millis() - tempoPressionado > 800)) {
        modoAfinadorMute = !modoAfinadorMute;     // segurou: liga/desliga o mute do afinador
        segurouTratado = true;
      } else if (leitura == HIGH && estadoBotaoAnt == LOW && !segurouTratado) {
        if (millis() - tempoPressionado > 35) {   // toque curto
          if (modoAfinadorMute) modoAfinadorMute = false;
          else modoDistorcao = !modoDistorcao;
        }
      }
      estadoBotaoAnt = leitura;
      atualizarLedRGB();
      vTaskDelay(pdMS_TO_TICKS(20));
    }

    while (Serial.available()) {                  // comandos: d, o, g, n (notch 60Hz)
      char c = Serial.read();
      if (c == 'd') despejar(ring, "ENTRADA");
      else if (c == 'o') despejar(outRing, "SAIDA");
      else if (c == 'g') { recalGate = true; Serial.println("[GATE] recalibrando: volume da guitarra no MAX e abafe as cordas por 2 s..."); }
      else if (c == 'n') {
        ativarNotch60 = !ativarNotch60;
        Serial.printf("[NOTCH 60Hz] %s\n", ativarNotch60 ? "LIGADO" : "DESLIGADO");
      }
      else if (c == 'l') {
  idxLongo = 0; longoPronto = false; gravandoLongo = true;
  Serial.println("[GRAVANDO 1.5s] Toque uma nota curta e deixe apagar...");
}
    }

    if (longoPronto) {
  longoPronto = false;
  Serial.printf("#INICIO LONGO fs=%d n=%d\n", FS_HZ, N_LONGO);
  for (int i = 0; i < N_LONGO; i++) {
    Serial.print(bufLongo[i]);
    Serial.print((i % 16 == 15) ? '\n' : ',');
  }
  Serial.println("#FIM");
}

    if (gateNovo) {
      gateNovo = false;
      Serial.printf("[GATE] ruido medio=%.0f pico=%.0f -> abre=%.0f fecha=%.0f (Clean piso=%.0f%% | Dist piso=%.0f%%)\n",
                    ruidoMedio, ruidoPico, gateAbre, gateFecha, GATE_PISO_CLEAN * 100.0f, GATE_PISO_DIST * 100.0f);
    }

    uint32_t fim = idxEscrita;
    if (fim < N_JANELA) continue;

    int mn = 4095, mx = 0;
    float soma = 0.0f;
    for (int i = 0; i < N_JANELA; i++) {
      int v = ring[(fim - N_JANELA + i) & (TAM_RING - 1)];
      x[i] = (int16_t)v;
      if (v < mn) mn = v;
      if (v > mx) mx = v;
      soma += v;
    }
    float media = soma / N_JANELA;
    float r0 = 0.0f;
    for (int i = 0; i < N_JANELA; i++) {
      x[i] = (int16_t)lroundf(x[i] - media);
      r0 += (float)x[i] * x[i];
    }
    float rmsMV = sqrtf(r0 / N_JANELA) * mvPorCont;
    float vppMV = (mx - mn) * mvPorCont;
    float vbiasV = (dcAtualMon * mvPorCont) / 1000.0f;

    // afinador: autocorrelacao
    bool achou = false;
    float f0 = 0.0f, midi = 0.0f, conf = 0.0f;
    if (!calibrando && rmsMV >= LIMIAR_RMS_MV && r0 > 1.0f) {
      int lagMin = max(2, FS_HZ / 1000);          // ate 1000 Hz
      int lagMax = min(LAG_MAX, FS_HZ / 70);      // a partir de 70 Hz
      for (int lag = 1; lag <= lagMax + 1; lag++) {
        float s = 0.0f;
        for (int i = 0; i < N_JANELA - lag; i++) s += (float)x[i] * x[i + lag];
        r[lag] = s;
      }
      int lag0 = 1;
      while (lag0 <= lagMax && r[lag0] > 0) lag0++;
      if (lag0 <= lagMax) {
        int melhor = max(lag0, lagMin);
        for (int lag = melhor; lag <= lagMax; lag++) if (r[lag] > r[melhor]) melhor = lag;
        conf = r[melhor] / r0;
        if (melhor > 1 && conf >= CONF_MIN) {
          float a = r[melhor - 1], b = r[melhor], c = r[melhor + 1];
          float den = a - 2.0f * b + c;
          float delta = (fabsf(den) > 1e-9f) ? 0.5f * (a - c) / den : 0.0f;
          f0 = (float)FS_HZ / (melhor + delta);
          midi = 69.0f + 12.0f * log2f(f0 / 440.0f);
          achou = true;
        }
      }
    }

    if (achou) { semPitch = 0; hist[nh % 5] = midi; nh++; }
    else if (++semPitch >= 3) nh = 0;
    int cnt = min(nh, 5);
    bool estavel = false;
    float midiMed = 0.0f;
    if (cnt >= 3) {
      float t[5];
      for (int i = 0; i < cnt; i++) t[i] = hist[i];
      for (int i = 1; i < cnt; i++) {
        float v = t[i]; int j = i - 1;
        while (j >= 0 && t[j] > v) { t[j + 1] = t[j]; j--; }
        t[j + 1] = v;
      }
      midiMed = t[cnt / 2];
      estavel = true;
    }
    int mNota = (int)lroundf(midiMed);
    float centsMed = (midiMed - mNota) * 100.0f;
    int notaIdx = ((mNota % 12) + 12) % 12;
    int oitava = mNota / 12 - 1;

    digitalWrite(LED_VERDE,    estavel && fabsf(centsMed) <= TOL_CENTS);
    digitalWrite(LED_VERMELHO, estavel && fabsf(centsMed) >  TOL_CENTS);
    uiNotaEstavel = estavel; uiFreq = f0; uiCents = centsMed;
    uiNotaIdx = notaIdx; uiOitava = oitava;
    atualizarOLED();

    Serial.printf("Vbias=%.2fV | RMS=%4.0fmV | Vpp=%4.0fmV | env=%3.0f | Vol=%3.0f%% | Perd=%lu",
                  vbiasV, rmsMV, vppMV, envMon, (volAlvo / VOL_MAX) * 100.0f, (unsigned long)perdidas);
    Serial.printf(" | %s Drv=%.1fx %s", modoAfinadorMute ? "MUTE" : (modoDistorcao ? "DIST" : "CLEAN"),
                  driveAlvo, ativarNotch60 ? "N60" : "---");
    if (perdidas != ultimoPerd) { Serial.print(" [PERDENDO AMOSTRAS]"); ultimoPerd = perdidas; }
    if (clipCont != ultimoClip) { Serial.print(" [CLIP ADC]"); ultimoClip = clipCont; }
    if (vbiasV < 1.35f || vbiasV > 1.95f) Serial.print(" [VBIAS FORA DE 1,65 V]");
    if (calibrando) Serial.print(" [CALIBRANDO GATE: volume MAX e cordas abafadas]");
    else if (estavel) {
      char barra[8] = "-------";
      int pos = constrain((int)lroundf((centsMed / 25.0f) * 3.0f) + 3, 0, 6);
      barra[3] = '|';
      barra[pos] = 'O';
      Serial.printf(" | %5.1fHz %-2s%d [%s] %+3.0fc (conf %.2f)", f0, NOTAS[notaIdx], oitava, barra, centsMed, conf);
    } else {
      Serial.print(rmsMV >= LIMIAR_RMS_MV ? " | sem pitch definido" : " | silencio");
    }
    Serial.println();
  }
}

// =====================================================================
// SETUP E AUTODIAGNOSTICO
// =====================================================================
void setup() {
  WiFi.mode(WIFI_OFF);
  btStop();
  Serial.begin(115200);
  delay(400);
  Serial.println("\n==================== PEDALEIRA ESP32 DSP v4 ====================");

  pinMode(LED_VERMELHO, OUTPUT);
  pinMode(LED_VERDE, OUTPUT);
  pinMode(LED_RGB_R, OUTPUT);
  pinMode(LED_RGB_G, OUTPUT);
  pinMode(LED_RGB_B, OUTPUT);
  pinMode(PINO_BOTAO, INPUT_PULLUP);
  setCorRGB(true, true, true);                    // Branco durante inicializacao

  Wire.begin(OLED_SDA, OLED_SCL);
  if (display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    oledOk = true;
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(2);
    display.setCursor(10, 16);
    display.println("ESP32 DSP");
    display.setTextSize(1);
    display.setCursor(18, 42);
    display.println("Pedaleira Guitar v4");
    display.display();
  } else {
    Serial.println("[AVISO] OLED 0x3C nao encontrado (confira SDA=D23 e SCL=D22).");
  }

  analogReadResolution(12);
  analogSetPinAttenuation(PINO_AUDIO_IN, ADC_11db);
  analogSetPinAttenuation(PINO_POT_VOL, ADC_11db);
  analogSetPinAttenuation(PINO_POT_DRIVE, ADC_11db);

  Serial.println("Aguardando o Vbias estabilizar (2,5 s)...");
  digitalWrite(LED_VERDE, HIGH); digitalWrite(LED_VERMELHO, HIGH);
  delay(2500);
  digitalWrite(LED_VERDE, LOW); digitalWrite(LED_VERMELHO, LOW);

  // 1. velocidade do ADC -> escolhe o oversample
  uint32_t t0 = micros();
  uint32_t somaC = 0, somaMV = 0;
  for (int i = 0; i < 256; i++) somaC += analogRead(PINO_AUDIO_IN);
  float tAdc = (micros() - t0) / 256.0f;
  for (int i = 0; i < 64; i++) somaMV += analogReadMilliVolts(PINO_AUDIO_IN);
  dcInicial = somaC / 256.0f;
  float vRepouso = (somaMV / 64.0f) / 1000.0f;
  mvPorCont = (dcInicial > 10.0f) ? ((somaMV / 64.0f) / dcInicial) : 0.805f;

  float periodoUs = 1e6f / FS_HZ;
  oversample = (int)floorf(0.75f * periodoUs / tAdc);
  if (oversample < 1) oversample = 1;
  if (oversample > OVERSAMPLE_MAX) oversample = OVERSAMPLE_MAX;
  Serial.printf("[1] analogRead = %.1f us | periodo = %.1f us | oversample escolhido = %dx\n", tAdc, periodoUs, oversample);
  if (tAdc > 0.7f * periodoUs) {
    Serial.printf("    -> ADC LENTO para %d Hz. Reduza FS_HZ para no maximo %d.\n", FS_HZ, (int)(0.7e6f / tAdc));
  }

  // 2. ponto DC
  Serial.printf("[2] Vbias = %.2f V (%.0f contagens) ", vRepouso, dcInicial);
  if (vRepouso >= 1.45f && vRepouso <= 1.85f) Serial.println("-> OK");
  else if (vRepouso < 0.30f) Serial.println("-> ERRO: perto de 0 V (confira Ra, +3V3 do MCP602 ou curto no GND)");
  else if (vRepouso > 2.90f) Serial.println("-> ERRO: perto de 3,3 V (confira Rb ao GND)");
  else Serial.println("-> ATENCAO: fora de 1,65 V (confira Ra e Rb de 100k)");

  // 3. I2S
  i2s.setPins(26, 25, 27);
  if (!i2s.begin(I2S_MODE_STD, FS_HZ, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO)) {
    Serial.println("[3] I2S: FALHA AO INICIAR");
    while (true) { digitalWrite(LED_VERMELHO, !digitalRead(LED_VERMELHO)); delay(200); }
  }
  Serial.printf("[3] I2S OK (BCK=26, LCK=25, DIN=27 @ %d Hz)\n", FS_HZ);
  Serial.println("[4] Calibrando o gate: deixe o VOLUME DA GUITARRA NO MAXIMO e abafe as cordas por 2 s.");
  Serial.println("    Comandos: d = entrada | o = saida | g = recalibrar gate | n = ligar/desligar Notch 60Hz");
  Serial.println("================================================================\n");

  xTaskCreatePinnedToCore(tarefaAudio,   "audio",   6144, NULL, 5, &hAudio, 1);
  xTaskCreatePinnedToCore(tarefaAnalise, "analise", 8192, NULL, 1, NULL,    0);

  timerAmostra = timerBegin(1000000);
  timerAttachInterrupt(timerAmostra, &onTimer);
  timerAlarm(timerAmostra, 1000000 / FS_HZ, true, 0);
}

void loop() {
  vTaskDelay(portMAX_DELAY);
}