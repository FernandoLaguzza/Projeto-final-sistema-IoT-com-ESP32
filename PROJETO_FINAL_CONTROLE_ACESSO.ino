/*
  Projeto Final - Sistemas Embarcados e Prototipação (POLI/UPE)
  Professor: Emmanuel Andrade
  Alunos: Fernando Laguzza de Oliveira Filho e José Filipe Soares

  Sistema IoT de Controle de Acesso e Segurança Patrimonial com ESP32
  Aplicação: salas técnicas e almoxarifados, onde é preciso controlar quem entra
  sem depender só de chave e acompanhar a segurança do ambiente.

  O que o sistema faz:
   - Trava de porta com micro servo, aberta por senha no teclado matricial,
     pelo Bluetooth (celular) ou pelo ThingsBoard (comando RPC).
   - 3 senhas erradas seguidas bloqueiam a fechadura por um tempo.
   - Botão que simula o sensor de inclinação (SW-200D), lido por interrupção:
     se for acionado com a trava fechada (porta/caixa mexida), dispara o alarme
     de arrombamento.
   - NTC 10k mede a temperatura: acima do limite liga a ventilação (simulado pelo LED amarelo) e alarma.
   - LDR detecta luz acesa na sala (presença).
   - Bluetooth Classic para operar sem internet (destravar, trancar, trocar senha
     e consultar status).
   - Wi-Fi + MQTT: telemetria e eventos para o ThingsBoard e para o Node-RED
     (que grava o histórico no SQLite). Se a rede cair, a fechadura continua
     funcionando e a conexão volta sozinha.

  Teclado: 0-9 digita a senha | # confirma | * apaga | D tranca

  Comandos (Bluetooth ou Serial, terminados com Enter):
    DESTRAVAR <senha>        abre a trava
    TRANCAR                  fecha a trava
    SENHA <antiga> <nova>    troca a senha (4 a 8 dígitos)
    STATUS                   mostra o estado geral
    TEMP                     mostra a temperatura e a luminosidade
    (qualquer outra coisa responde ERRO COMANDO)

  Arduino IDE: placa "ESP32 Dev Module"
  Bibliotecas: Keypad e PubSubClient.
*/

#include <WiFi.h>
#include <PubSubClient.h>
#include <Preferences.h>
#include <Keypad.h>
#include <BluetoothSerial.h>

// ===========================================================================
// CONFIGURAÇÃO DE REDE
// ===========================================================================
const char *WIFI_SSID  = "NOME_DA_REDE";
const char *WIFI_SENHA = "SENHA_DA_REDE";

const char *ID_DISPOSITIVO = "sala-tecnica-01";   // aparece nos tópicos MQTT

// ThingsBoard (o token do device vai no lugar do usuário MQTT)
const char *TB_HOST  = "192.168.0.100";           // IP do PC com o ThingsBoard
const int   TB_PORTA = 1883;
const char *TB_TOKEN = "TOKEN_DO_DEVICE";

// Broker que o Node-RED escuta (Aedes/Mosquitto). Porta 1884 porque o
// ThingsBoard já usa a 1883 no mesmo computador.
const char *BROKER_HOST  = "192.168.0.100";
const int   BROKER_PORTA = 1884;

const char *SENHA_PADRAO = "1234";                // só vale até alguém trocar a senha

// ===========================================================================
// PINOS
// ===========================================================================
byte pinosLinhas[4]  = {13, 14, 27, 26};          // linhas do teclado (saídas)
byte pinosColunas[4] = {25, 33, 18, 19};          // colunas do teclado (entradas com pull-up)

const int PIN_INCLINACAO = 32;   // botão (simula o SW-200D), entrada digital com interrupção
const int PIN_SERVO      = 23;   // saída PWM (trava)
const int PIN_LED        = 4;    // saída PWM (sinalização)
const int PIN_BUZZER     = 21;   // saída PWM (tons do alarme)
const int PIN_VENT       = 22;   // saída digital (ventilação)
const int PIN_NTC        = 34;   // entrada analógica ADC1
const int PIN_LDR        = 35;   // entrada analógica ADC1 (ADC1 funciona junto com o Wi-Fi)

// ===========================================================================
// CONSTANTES DO SISTEMA
// ===========================================================================
const int ANGULO_TRANCADO    = 0;
const int ANGULO_DESTRANCADO = 90;

const int TAMANHO_MIN_SENHA = 4;
const int TAMANHO_MAX_SENHA = 8;
const int MAX_TENTATIVAS    = 3;

const unsigned long TEMPO_BLOQUEIO_MS     = 30000;   // bloqueio após 3 erros
const unsigned long TEMPO_AUTO_TRANCAR_MS = 10000;   // a trava fecha sozinha
const unsigned long TEMPO_LIMITE_DIGITAR_MS = 8000;  // apaga senha digitada pela metade
const unsigned long TEMPO_DEBOUNCE_MS     = 200;     // debounce do botão de inclinação

const float LIMITE_TEMPERATURA_C = 45.0;   // acima disso: alarme + ventilação
const float HISTERESE_TEMPERATURA_C = 3.0; // só normaliza abaixo de 42 °C
const float LIMITE_LUZ_PCT = 60.0;         // acima disso: luz acesa / presença
const float HISTERESE_LUZ_PCT = 5.0;
const float AJUSTE_TEMPERATURA_C = 0.0;    // correção após comparar com um termômetro

// Divisor de tensão do NTC: 3V3 -> resistor fixo -> GPIO34 -> NTC -> GND
const float VCC_MV      = 3300.0;
const float R_FIXO      = 10000.0;    // ohms
const float R0_NTC      = 10000.0;    // resistência do NTC a 25 °C
const float T0_KELVIN   = 298.15;     // 25 °C em Kelvin
const float BETA_NTC    = 3950.0;     // coeficiente Beta do NTC

const int NUM_AMOSTRAS = 20;                         // média de amostras nas leituras analógicas
const unsigned long INTERVALO_LEITURA_MS = 200;
const unsigned long INTERVALO_TELEMETRIA_MS = 5000;
const unsigned long INTERVALO_WIFI_MS = 10000;
const unsigned long INTERVALO_MQTT_MS = 5000;

// Frequências dos sons (Hz).
const int FREQ_TECLA = 2700;
const int FREQ_ACERTO = 3300;          // senha certa: mais agudo
const int FREQ_ERRO = 2000;            // senha errada: mais grave
const int FREQ_SUPERAQUECIMENTO = 2700;
const int FREQ_SIRENE_A = 2400;        // sirene de arrombamento alterna entre A e B
const int FREQ_SIRENE_B = 3000;

// Brilho do LED (0 a 255) e canais PWM
const int BRILHO_TRANCADO = 40;
const int BRILHO_ABERTO   = 255;
const int CANAL_LED    = 4;      // canais PWM fixos, em timers diferentes do servo
const int CANAL_BUZZER = 6;
const int FREQ_LED_HZ  = 5000;
const int BITS_PWM     = 8;

// PWM do servo: 50 Hz, 14 bits, pulso de 0,5 ms (0 graus) a 2,4 ms (180 graus)
const int CANAL_SERVO  = 0;
const int FREQ_SERVO_HZ = 50;
const int BITS_SERVO   = 14;
const int PULSO_MIN_US = 500;
const int PULSO_MAX_US = 2400;

const int  MODO_INTERRUPCAO = FALLING; // FALLING: botão apertado liga o pino ao GND (pull-up interno)

const char *TOPICO_TB_TELEMETRIA = "v1/devices/me/telemetry";
const char *TOPICO_TB_RPC        = "v1/devices/me/rpc/request/+";
const char *NOME_BLUETOOTH       = "ControleAcesso";

// ===========================================================================
// OBJETOS E VARIÁVEIS GLOBAIS
// ===========================================================================
char mapaTeclas[4][4] = {
  {'1', '2', '3', 'A'},
  {'4', '5', '6', 'B'},
  {'7', '8', '9', 'C'},
  {'*', '0', '#', 'D'}
};
Keypad teclado = Keypad(makeKeymap(mapaTeclas), pinosLinhas, pinosColunas, 4, 4);

Preferences memoria;
BluetoothSerial SerialBT;

WiFiClient clienteTb;
WiFiClient clienteBroker;
PubSubClient mqttTb(clienteTb);
PubSubClient mqttBroker(clienteBroker);
String topicoTelemetria;     // acesso/<id>/telemetria (Node-RED)
String topicoEventos;        // acesso/<id>/eventos (Node-RED)

// estado do sistema
bool travaAberta = false;
bool bloqueado = false;
bool alarmeArrombamento = false;
bool alarmeTemperatura = false;
bool presenca = false;
bool ventilacaoLigada = false;
int tentativasErradas = 0;
float temperaturaC = 0;
float luminosidade = 0;
unsigned long instanteAbertura = 0;
unsigned long instanteFimBloqueio = 0;

String senhaAtual;
String senhaDigitada = "";
unsigned long instanteUltimaTecla = 0;

String bufferSerial = "";
String bufferBluetooth = "";

// bipe curto (teclas, acerto, erro)
int freqBipe = 0;
unsigned long instanteFimBipe = 0;

// o botão de inclinação avisa por interrupção; o resto é tratado no loop
volatile bool inclinou = false;
volatile unsigned long instanteUltimaInclinacao = 0;

// declaração antecipada (usadas antes de serem definidas)
void publicarTelemetria();
void registrarEvento(const char *tipo, const char *origem, const char *resultado);

// ===========================================================================
// PWM
// ===========================================================================
void pwmIniciar(int pino, int canal, int freq, int bits) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttachChannel(pino, freq, bits, canal);   // canal fixo: não disputa o timer do servo
#else
  ledcSetup(canal, freq, bits);
  ledcAttachPin(pino, canal);
#endif
}

void pwmEscrever(int pino, int canal, int valor) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pino, valor);
#else
  ledcWrite(canal, valor);
#endif
}

void pwmTom(int pino, int canal, int freq) {      // freq = 0 desliga o som
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWriteTone(pino, freq);
#else
  ledcWriteTone(canal, freq);
#endif
}

// Servo comandado direto pelo PWM do ESP32 (50 Hz)
void servoIniciar() {
  pwmIniciar(PIN_SERVO, CANAL_SERVO, FREQ_SERVO_HZ, BITS_SERVO);
}

// converte o ângulo (0 a 180) na largura do pulso e depois no valor do PWM
void servoAngulo(int angulo) {
  long pulsoUs = PULSO_MIN_US + (long)(PULSO_MAX_US - PULSO_MIN_US) * angulo / 180;
  long periodoUs = 1000000L / FREQ_SERVO_HZ;
  long valorPwm = pulsoUs * (1L << BITS_SERVO) / periodoUs;
  pwmEscrever(PIN_SERVO, CANAL_SERVO, valorPwm);
}

// ===========================================================================
// SENSORES
// ===========================================================================
// média de várias leituras em milivolts (o ADC do ESP32 tem ruído)
float lerMediaMilivolts(int pino) {
  long soma = 0;
  for (int i = 0; i < NUM_AMOSTRAS; i++) {
    soma += analogReadMilliVolts(pino);
  }
  return soma / (float)NUM_AMOSTRAS;
}

// temperatura em °C: tensão do divisor -> resistência do NTC -> equação Beta
float lerTemperatura() {
  float tensao = lerMediaMilivolts(PIN_NTC);
  if (tensao < 1) tensao = 1;                     // evita divisão por zero
  if (tensao > VCC_MV - 1) tensao = VCC_MV - 1;
  float resistenciaNtc = R_FIXO * tensao / (VCC_MV - tensao);
  float inversoT = 1.0 / T0_KELVIN + log(resistenciaNtc / R0_NTC) / BETA_NTC;
  return 1.0 / inversoT - 273.15 + AJUSTE_TEMPERATURA_C;
}

// luminosidade em % (0 = escuro, 100 = muita luz)
// ligação: 3V3 -> LDR -> GPIO35 -> resistor 10k -> GND
float lerLuminosidade() {
  long soma = 0;
  for (int i = 0; i < NUM_AMOSTRAS; i++) {
    soma += analogRead(PIN_LDR);
  }
  float media = soma / (float)NUM_AMOSTRAS;
  return media * 100.0 / 4095.0;
}

void atualizarSensores() {
  static unsigned long ultimaLeitura = 0;
  if (millis() - ultimaLeitura < INTERVALO_LEITURA_MS) return;
  ultimaLeitura = millis();
  temperaturaC = lerTemperatura();
  luminosidade = lerLuminosidade();
}

// interrupção do botão de inclinação: só marca que aconteceu (rápida e curta)
void IRAM_ATTR aoInclinar() {
  unsigned long agora = millis();
  if (agora - instanteUltimaInclinacao > TEMPO_DEBOUNCE_MS) {
    inclinou = true;
    instanteUltimaInclinacao = agora;
  }
}

// ===========================================================================
// ATUADORES
// ===========================================================================
void aplicarTrava() {
  servoAngulo(travaAberta ? ANGULO_DESTRANCADO : ANGULO_TRANCADO);
}

void ligarVentilacao(bool ligar) {
  ventilacaoLigada = ligar;
  digitalWrite(PIN_VENT, ligar ? HIGH : LOW);
}

void tocarBipe(int freq, int duracaoMs) {
  freqBipe = freq;
  instanteFimBipe = millis() + duracaoMs;
}

// o LED mostra o estado do sistema pelo brilho e pelo piscar
void atualizarLed() {
  unsigned long t = millis();
  int brilho;
  if (alarmeArrombamento)      brilho = ((t / 100) % 2) ? 255 : 0;    // pisca rápido
  else if (bloqueado)          brilho = ((t / 500) % 2) ? 255 : 0;    // pisca lento
  else if (alarmeTemperatura)  brilho = ((t / 250) % 2) ? 160 : 20;   // pulsa
  else if (travaAberta)        brilho = BRILHO_ABERTO;
  else                         brilho = BRILHO_TRANCADO;
  pwmEscrever(PIN_LED, CANAL_LED, brilho);
}

// buzzer: sirene no arrombamento, bipes no superaquecimento, bipe curto nos demais casos
void atualizarBuzzer() {
  unsigned long t = millis();
  int freq = 0;
  if (alarmeArrombamento)         freq = ((t / 250) % 2) ? FREQ_SIRENE_B : FREQ_SIRENE_A;
  else if (alarmeTemperatura)     freq = ((t % 1000) < 150) ? FREQ_SUPERAQUECIMENTO : 0;
  else if ((long)(instanteFimBipe - t) > 0) freq = freqBipe;

  static int freqAnterior = -1;
  if (freq != freqAnterior) {         // só mexe no PWM quando o tom muda
    pwmTom(PIN_BUZZER, CANAL_BUZZER, freq);
    freqAnterior = freq;
  }
}

// ===========================================================================
// MQTT: publicação
// ===========================================================================
void publicarTelemetria() {
  char json[300];
  snprintf(json, sizeof(json),
           "{\"trava_aberta\":%d,\"bloqueado\":%d,\"temperatura\":%.1f,\"luminosidade\":%.1f,"
           "\"presenca\":%d,\"alarme_arrombamento\":%d,\"alarme_temperatura\":%d,"
           "\"ventilacao\":%d,\"tentativas_erradas\":%d}",
           travaAberta, bloqueado, temperaturaC, luminosidade,
           presenca, alarmeArrombamento, alarmeTemperatura,
           ventilacaoLigada, tentativasErradas);

  if (mqttTb.connected())     mqttTb.publish(TOPICO_TB_TELEMETRIA, json);
  if (mqttBroker.connected()) mqttBroker.publish(topicoTelemetria.c_str(), json);
}

// evento = algo que aconteceu (acesso, alarme, bloqueio...). O Node-RED grava cada um no banco.
void registrarEvento(const char *tipo, const char *origem, const char *resultado) {
  Serial.printf("[EVENTO] %s | %s | %s\n", tipo, origem, resultado);
  if (!mqttBroker.connected()) return;
  char json[160];
  snprintf(json, sizeof(json), "{\"tipo\":\"%s\",\"origem\":\"%s\",\"resultado\":\"%s\"}",
           tipo, origem, resultado);
  mqttBroker.publish(topicoEventos.c_str(), json);
}

// ===========================================================================
// LÓGICA DA FECHADURA
// ===========================================================================
// devolve 0 = senha certa, 1 = senha errada, 2 = sistema bloqueado
int verificarSenha(String senha, const char *origem) {
  if (bloqueado) {
    registrarEvento("acesso", origem, "bloqueado");
    return 2;
  }
  if (senha == senhaAtual) {
    tentativasErradas = 0;
    return 0;
  }
  tentativasErradas++;
  registrarEvento("acesso", origem, "senha_errada");
  if (tentativasErradas >= MAX_TENTATIVAS) {
    bloqueado = true;
    instanteFimBloqueio = millis() + TEMPO_BLOQUEIO_MS;
    registrarEvento("bloqueio", origem, "ativado");
  }
  publicarTelemetria();
  return 1;
}

void destrancar(const char *origem) {
  travaAberta = true;
  instanteAbertura = millis();
  tentativasErradas = 0;
  alarmeArrombamento = false;      // quem abriu está autorizado, então o alarme é limpo
  aplicarTrava();
  registrarEvento("acesso", origem, "destrancou");
  publicarTelemetria();
}

void trancar(const char *origem) {
  if (!travaAberta) return;
  travaAberta = false;
  aplicarTrava();
  registrarEvento("trava", origem, "trancou");
  publicarTelemetria();
}

// bipe de acerto (agudo) ou de erro (grave)
void bipeResultadoSenha(int resultado) {
  if (resultado == 0) tocarBipe(FREQ_ACERTO, 150);
  else                tocarBipe(FREQ_ERRO, 300);
}

// alarme de temperatura com histerese para não ficar ligando e desligando
void verificarTemperatura() {
  if (!alarmeTemperatura && temperaturaC >= LIMITE_TEMPERATURA_C) {
    alarmeTemperatura = true;
    ligarVentilacao(true);
    registrarEvento("alarme", "temperatura", "superaquecimento");
    publicarTelemetria();
  } else if (alarmeTemperatura && temperaturaC <= LIMITE_TEMPERATURA_C - HISTERESE_TEMPERATURA_C) {
    alarmeTemperatura = false;
    ligarVentilacao(false);
    registrarEvento("alarme", "temperatura", "normalizado");
    publicarTelemetria();
  }
}

// presença: luz acesa na sala (também com histerese)
void verificarPresenca() {
  bool novaPresenca = presenca;
  if (!presenca && luminosidade >= LIMITE_LUZ_PCT) novaPresenca = true;
  if (presenca && luminosidade <= LIMITE_LUZ_PCT - HISTERESE_LUZ_PCT) novaPresenca = false;
  if (novaPresenca != presenca) {
    presenca = novaPresenca;
    registrarEvento("presenca", "ldr", presenca ? "detectada" : "encerrada");
    publicarTelemetria();
  }
}

// trata o aviso da interrupção: inclinou com a trava fechada = tentativa de arrombamento
void verificarInclinacao() {
  if (!inclinou) return;
  inclinou = false;
  if (!travaAberta && !alarmeArrombamento) {
    alarmeArrombamento = true;
    registrarEvento("alarme", "inclinacao", "arrombamento");
    publicarTelemetria();
  }
}

// fim do bloqueio e fechamento automático (tudo com millis(), sem delay)
void verificarTempos() {
  unsigned long agora = millis();
  if (bloqueado && (long)(agora - instanteFimBloqueio) >= 0) {
    bloqueado = false;
    tentativasErradas = 0;
    registrarEvento("bloqueio", "sistema", "encerrado");
    publicarTelemetria();
  }
  if (travaAberta && agora - instanteAbertura >= TEMPO_AUTO_TRANCAR_MS) {
    trancar("automatico");
  }
}

// ===========================================================================
// TECLADO
// ===========================================================================
void tratarTeclado() {
  char tecla = teclado.getKey();        // não bloqueia: devolve 0 se nada foi apertado
  if (tecla) {
    instanteUltimaTecla = millis();
    tocarBipe(FREQ_TECLA, 40);

    if (tecla >= '0' && tecla <= '9') {
      if (senhaDigitada.length() < TAMANHO_MAX_SENHA) senhaDigitada += tecla;
    } else if (tecla == '*') {
      senhaDigitada = "";
    } else if (tecla == '#') {
      if (senhaDigitada.length() >= TAMANHO_MIN_SENHA) {
        int resultado = verificarSenha(senhaDigitada, "teclado");
        if (resultado == 0) destrancar("teclado");
        bipeResultadoSenha(resultado);
      } else {
        tocarBipe(FREQ_ERRO, 300);
      }
      senhaDigitada = "";
    } else if (tecla == 'D') {
      trancar("teclado");
      senhaDigitada = "";
    }
  }
  // se parou de digitar, descarta o que estava na tela
  if (senhaDigitada.length() > 0 && millis() - instanteUltimaTecla > TEMPO_LIMITE_DIGITAR_MS) {
    senhaDigitada = "";
  }
}

// ===========================================================================
// COMANDOS (Bluetooth e Serial usam o mesmo código)
// ===========================================================================
// monta a linha aos poucos, sem travar; devolve true quando chegou o Enter
bool lerLinha(Stream &porta, String &buffer) {
  while (porta.available()) {
    char c = porta.read();
    if (c == '\n' || c == '\r') {
      if (buffer.length() > 0) return true;
    } else if (buffer.length() < 60) {
      buffer += c;
    }
  }
  return false;
}

// separa "COMANDO arg1 arg2" em palavras
void separarPalavras(String linha, String palavras[], int quantidade) {
  for (int i = 0; i < quantidade; i++) {
    linha.trim();
    int espaco = linha.indexOf(' ');
    if (espaco < 0) {
      palavras[i] = linha;
      linha = "";
    } else {
      palavras[i] = linha.substring(0, espaco);
      linha = linha.substring(espaco + 1);
    }
  }
}

bool senhaValida(String senha) {
  if (senha.length() < TAMANHO_MIN_SENHA || senha.length() > TAMANHO_MAX_SENHA) return false;
  for (unsigned int i = 0; i < senha.length(); i++) {
    if (senha[i] < '0' || senha[i] > '9') return false;
  }
  return true;
}

void salvarSenha(String nova) {
  senhaAtual = nova;
  memoria.begin("acesso", false);
  memoria.putString("senha", senhaAtual);   // guarda na flash para não perder ao reiniciar
  memoria.end();
}

// mensagem de erro padrão quando a senha falha
void responderErroSenha(Stream &saida, int resultado) {
  if (resultado == 1) saida.printf("ERRO SENHA (tentativa %d de %d)\n", tentativasErradas, MAX_TENTATIVAS);
  else                saida.println("ERRO BLOQUEADO");
}

void processarComando(String linha, Stream &saida, const char *origem) {
  String p[3];
  separarPalavras(linha, p, 3);
  String comando = p[0];
  comando.toUpperCase();

  if (comando == "DESTRAVAR") {
    if (p[1] == "") { saida.println("ERRO FORMATO: DESTRAVAR <senha>"); return; }
    int resultado = verificarSenha(p[1], origem);
    bipeResultadoSenha(resultado);
    if (resultado == 0) {
      destrancar(origem);
      saida.println("OK DESTRANCADA");
    } else {
      responderErroSenha(saida, resultado);
    }

  } else if (comando == "TRANCAR") {
    trancar(origem);
    saida.println("OK TRANCADA");

  } else if (comando == "SENHA") {
    if (p[1] == "" || p[2] == "") { saida.println("ERRO FORMATO: SENHA <antiga> <nova>"); return; }
    int resultado = verificarSenha(p[1], origem);   // senha antiga também conta como tentativa
    bipeResultadoSenha(resultado);
    if (resultado != 0) { responderErroSenha(saida, resultado); return; }
    if (!senhaValida(p[2])) { saida.println("ERRO FORMATO: a nova senha deve ter 4 a 8 digitos"); return; }
    salvarSenha(p[2]);
    registrarEvento("senha", origem, "alterada");
    saida.println("OK SENHA ALTERADA");

  } else if (comando == "STATUS") {
    saida.printf("TRAVA=%s BLOQUEADO=%d ARROMBAMENTO=%d SUPERAQUECIMENTO=%d PRESENCA=%d VENTILACAO=%d TENTATIVAS=%d\n",
                 travaAberta ? "ABERTA" : "FECHADA", bloqueado, alarmeArrombamento,
                 alarmeTemperatura, presenca, ventilacaoLigada, tentativasErradas);

  } else if (comando == "TEMP") {
    saida.printf("TEMPERATURA=%.1fC LUMINOSIDADE=%.0f%%\n", temperaturaC, luminosidade);

  } else {
    saida.println("ERRO COMANDO");
  }
}

// ===========================================================================
// COMANDOS RPC DO THINGSBOARD
// ===========================================================================
void aoReceberMensagem(char *topico, byte *carga, unsigned int tamanho) {
  String mensagem = "";
  for (unsigned int i = 0; i < tamanho; i++) mensagem += (char)carga[i];

  // a resposta vai para o mesmo número de pedido, trocando request por response
  String topicoResposta = String(topico);
  topicoResposta.replace("/request/", "/response/");

  // "destrancar" precisa ser testado antes porque contém a palavra "trancar"
  if (mensagem.indexOf("destrancar") >= 0) {
    destrancar("remoto");
    mqttTb.publish(topicoResposta.c_str(), "{\"ok\":true}");
  } else if (mensagem.indexOf("trancar") >= 0) {
    trancar("remoto");
    mqttTb.publish(topicoResposta.c_str(), "{\"ok\":true}");
  } else {
    mqttTb.publish(topicoResposta.c_str(), "{\"erro\":\"metodo_desconhecido\"}");
  }
}

// ===========================================================================
// CONEXÕES (tentam de novo sozinhas, sem travar o resto do programa)
// ===========================================================================
void manterWifi() {
  static unsigned long ultimaTentativa = 0;
  if (WiFi.status() == WL_CONNECTED) return;
  if (millis() - ultimaTentativa < INTERVALO_WIFI_MS) return;
  ultimaTentativa = millis();
  WiFi.begin(WIFI_SSID, WIFI_SENHA);
}

void manterThingsBoard() {
  static unsigned long ultimaTentativa = 0;
  if (strlen(TB_TOKEN) == 0) return;                       // sem token = desativado
  if (WiFi.status() != WL_CONNECTED || mqttTb.connected()) return;
  if (millis() - ultimaTentativa < INTERVALO_MQTT_MS) return;
  ultimaTentativa = millis();
  // no ThingsBoard o token é enviado como nome de usuário, com senha vazia
  if (mqttTb.connect(ID_DISPOSITIVO, TB_TOKEN, "")) {
    mqttTb.subscribe(TOPICO_TB_RPC);
    Serial.println("ThingsBoard conectado");
  }
}

void manterBroker() {
  static unsigned long ultimaTentativa = 0;
  if (strlen(BROKER_HOST) == 0) return;                    // sem host = desativado
  if (WiFi.status() != WL_CONNECTED || mqttBroker.connected()) return;
  if (millis() - ultimaTentativa < INTERVALO_MQTT_MS) return;
  ultimaTentativa = millis();
  String idCliente = String(ID_DISPOSITIVO) + "-nodered";
  if (mqttBroker.connect(idCliente.c_str())) {
    Serial.println("Broker do Node-RED conectado");
  }
}

// ===========================================================================
// SETUP
// ===========================================================================
void setup() {
  Serial.begin(115200);

  // entradas e saídas digitais
  pinMode(PIN_INCLINACAO, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_INCLINACAO), aoInclinar, MODO_INTERRUPCAO);
  digitalWrite(PIN_VENT, LOW);    // começa desligado, sem pulso no boot
  pinMode(PIN_VENT, OUTPUT);

  // saídas PWM: servo, LED e buzzer em canais diferentes
  servoIniciar();
  pwmIniciar(PIN_LED, CANAL_LED, FREQ_LED_HZ, BITS_PWM);
  pwmIniciar(PIN_BUZZER, CANAL_BUZZER, 2000, BITS_PWM);

  // senha guardada na flash (ou a padrão, se nunca foi trocada)
  memoria.begin("acesso", false);
  senhaAtual = memoria.getString("senha", SENHA_PADRAO);
  memoria.end();

  aplicarTrava();

  // tópicos do Node-RED
  topicoTelemetria = String("acesso/") + ID_DISPOSITIVO + "/telemetria";
  topicoEventos = String("acesso/") + ID_DISPOSITIVO + "/eventos";

  // Bluetooth, Wi-Fi e MQTT
  SerialBT.begin(NOME_BLUETOOTH);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_SENHA);

  mqttTb.setServer(TB_HOST, TB_PORTA);
  mqttTb.setCallback(aoReceberMensagem);
  mqttTb.setBufferSize(512);
  mqttTb.setSocketTimeout(2);             // não ficar muito tempo preso se o servidor estiver fora
  mqttBroker.setServer(BROKER_HOST, BROKER_PORTA);
  mqttBroker.setBufferSize(512);
  mqttBroker.setSocketTimeout(2);

  Serial.println("Sistema de controle de acesso iniciado.");
}

// ===========================================================================
// LOOP PRINCIPAL (sem delay: cada função só faz o que precisa e volta)
// ===========================================================================
void loop() {
  static unsigned long ultimaTelemetria = 0;

  // entradas e regras locais (funcionam mesmo sem Wi-Fi)
  atualizarSensores();
  tratarTeclado();
  verificarInclinacao();
  verificarTemperatura();
  verificarPresenca();
  verificarTempos();

  // comandos pelo monitor serial e pelo Bluetooth
  if (lerLinha(Serial, bufferSerial)) {
    processarComando(bufferSerial, Serial, "serial");
    bufferSerial = "";
  }
  if (lerLinha(SerialBT, bufferBluetooth)) {
    processarComando(bufferBluetooth, SerialBT, "bluetooth");
    bufferBluetooth = "";
  }

  // saídas de sinalização
  atualizarLed();
  atualizarBuzzer();

  // rede: se cair, reconecta sozinha e a telemetria volta a ser publicada
  manterWifi();
  manterThingsBoard();
  manterBroker();
  mqttTb.loop();
  mqttBroker.loop();

  // telemetria periódica
  if (millis() - ultimaTelemetria >= INTERVALO_TELEMETRIA_MS) {
    ultimaTelemetria = millis();
    publicarTelemetria();
    Serial.printf("Temp=%.1fC Luz=%.0f%% Trava=%s Wi-Fi=%d ThingsBoard=%d Broker=%d\n",
                  temperaturaC, luminosidade, travaAberta ? "aberta" : "fechada",
                  WiFi.status() == WL_CONNECTED, mqttTb.connected(), mqttBroker.connected());
  }
}
