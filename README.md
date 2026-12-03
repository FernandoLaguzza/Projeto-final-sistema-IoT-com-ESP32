# Sistema IoT de Controle de Acesso e Segurança Patrimonial com ESP32

Projeto final da disciplina **Sistemas Embarcados e Prototipação** (Prof. Emmanuel Andrade), Escola Politécnica de Pernambuco (POLI/UPE), 2026.

**Alunos:** Fernando Laguzza e José Filipe

**Link do vídeo:** https://youtu.be/zvqCMeRJh48

---

## 1. Descrição do projeto

**Problema.** Gestores de salas técnicas e almoxarifados precisam controlar quem entra no ambiente sem depender só de chave e saber quando a segurança do local é comprometida (porta forçada, calor excessivo, luz acesa fora de hora).

**Solução.** Uma fechadura eletrônica com ESP32 que:

- abre a porta por **senha no teclado**, pelo **celular via Bluetooth** (funciona sem internet) ou pelo **ThingsBoard** (comando remoto);
- bloqueia por 30 s depois de 3 senhas erradas seguidas;
- dispara **alarme de arrombamento** se o sensor de inclinação for acionado com a trava fechada;
- monitora a **temperatura** (NTC 10k) e liga a ventilação (relé) e o alarme se passar de 45 °C;
- detecta **luz acesa** na sala com um LDR (presença);
- envia telemetria e eventos por Wi-Fi/MQTT para o **ThingsBoard** (painel, alarmes e comandos) e para o **Node-RED**, que grava o histórico em **SQLite** para consulta e visualização no Grafana.

Se o Wi-Fi cair, a fechadura continua funcionando normalmente (teclado e Bluetooth) e a conexão volta sozinha.

## 2. Arquitetura

```
                 Bluetooth Classic
   Celular  <------------------------->  +-----------+
 (app terminal)                          |           |   MQTT :1883    +--------------+
                                         |   ESP32   |---------------->| ThingsBoard  |
   Teclado, botão, NTC, LDR  ----------> |           |<----------------| (alarmes,    |
   Servo, LED, buzzer, relé  <---------- |           |   RPC           |  RPC, painel)|
                                         +-----------+                 +--------------+
                                               |
                                               | MQTT :1884 (telemetria + eventos)
                                               v
                                   +-----------------------+      +---------+      +---------------------+
                                   | Broker (Aedes/Mosq.)  |----->| Node-RED|----->| SQLite -> [Grafana/ |
                                   +-----------------------+      +---------+      |  Metabase]          |
                                                                                   +---------------------+
```

## 3. Materiais

| Item | Observação |
|---|---|
| ESP32 DevKit (30 pinos) | Precisa ter  o Bluetooth Classic |
| Teclado matricial 4x4 (membrana) | 8 fios |
| Micro servo | Representa a trava da porta |
| LED + resistor de 330 Ω | Sinalização por PWM |
| Buzzer **passivo** | O ativo só apita e não muda de tom |
| Módulo relé 1 canal 5 V | Aciona a ventilação |
| NTC + resistor de 10 kΩ | Sensor de temperatura (divisor de tensão) |
| LDR + resistor de 10 kΩ | Sensor de luz (divisor de tensão) |
| Botão (push button) | Simula o sensor de inclinação SW-200D |
| Protoboard, jumpers, fonte de 5 V | Servo e relé em fonte externa, com GND comum ao ESP32 |

## 4. Software necessário

- **Arduino IDE** com o pacote **esp32 (Espressif Systems)**.
- Bibliotecas (Gerenciador de Bibliotecas): **Keypad**, **ESP32Servo** e **PubSubClient**. WiFi, Preferences e BluetoothSerial já vêm com o pacote do ESP32.
- **ThingsBoard** (Community Edition) rodando em um computador da mesma rede do ESP32.
- **Node-RED** com os nós `node-red-contrib-aedes` (ou um Mosquitto à parte) e `node-red-node-sqlite`.
- Um app de terminal Bluetooth no celular **Android** (por exemplo, Serial Bluetooth Terminal). O iPhone não conecta no modo Bluetooth Classic.

## 5. Como reproduzir (passo a passo)

### 5.1 Gravar o firmware

1. Monte o circuito conforme a seção 5.
2. Abra `firmware/controle_acesso_simples/controle_acesso_simples.ino` na Arduino IDE. O arquivo deve estar dentro de uma pasta com o mesmo nome.
3. Em **Ferramentas > Placa**, escolha **ESP32 Dev Module**.
4. **Importante:** em **Ferramentas > Partition Scheme**, escolha **Huge APP (3MB No OTA/1MB SPIFFS)**. Sem isso a compilação falha com `Sketch too big`, porque Wi-Fi e Bluetooth juntos não cabem na partição padrão.
5. No bloco **CONFIGURAÇÃO DE REDE** do início do arquivo, preencha:
   - `WIFI_SSID` e `WIFI_SENHA`: rede de **2,4 GHz** (o ESP32 não usa 5 GHz);
   - `TB_HOST`: IP do computador onde o ThingsBoard roda;
   - `TB_TOKEN`: *access token* do device (seção 7.3);
   - `BROKER_HOST` e `BROKER_PORTA`: broker que o Node-RED escuta (seção 7.4).
6. Compile e grave. Abra o Monitor Serial a **115200** com envio em "Nova linha".

### 5.2 Testar o funcionamento local (sem rede)

1. No Monitor Serial, digite `AJUDA` ou `STATUS` e confira a resposta.
2. No teclado, digite `1 2 3 4 #`. O servo vai a 90° e o LED fica forte. A trava fecha sozinha depois de 10 s, ou ao apertar `D`.
3. Digite 3 senhas erradas seguidas e veja o LED piscar devagar (bloqueio de 30 s).
4. Com a trava fechada, aperte o botão de inclinação: dispara a sirene. Para desligar, destrave com a senha correta.
5. Esquente o NTC acima de 45 °C: o relé liga e o buzzer apita. Volta ao normal abaixo de 42 °C.

## 6. Protocolo de comandos Bluetooth (e Serial)

Os mesmos comandos funcionam pelo Bluetooth e pelo Monitor Serial.

| Comando | Tipo | Resposta |
|---|---|---|
| `DESTRAVAR <senha>` | Altera a saída | `OK DESTRANCADA`, `ERRO SENHA (tentativa N de 3)` ou `ERRO BLOQUEADO` |
| `TRANCAR` | Altera a saída | `OK TRANCADA` |
| `SENHA <antiga> <nova>` | Altera a configuração | `OK SENHA ALTERADA`, `ERRO SENHA ...` ou `ERRO FORMATO: a nova senha deve ter 4 a 8 digitos` |
| `STATUS` | Consulta | `TRAVA=FECHADA BLOQUEADO=0 ARROMBAMENTO=0 SUPERAQUECIMENTO=0 PRESENCA=0 VENTILACAO=0 TENTATIVAS=0` |
| `TEMP` | Consulta | `TEMPERATURA=25.3C LUMINOSIDADE=40%` |
| qualquer outro texto | Inválido | `ERRO COMANDO` |

Senha padrão: **1234** (4 a 8 dígitos, só números). Depois de trocada, a nova senha fica salva na memória flash e sobrevive ao reinício. A senha antiga digitada em `SENHA` também conta como tentativa para o bloqueio.

Teclado: `0`–`9` digitam a senha, `#` confirma, `*` apaga e `D` tranca.


## 7. Parâmetros que podem ser ajustados (constantes no início do `.ino`)

| Constante | Padrão | Função |
|---|---|---|
| `LIMITE_TEMPERATURA_C` / `HISTERESE_TEMPERATURA_C` | 45 °C / 3 °C | Dispara o superaquecimento e só normaliza abaixo de 42 °C |
| `LIMITE_LUZ_PCT` / `HISTERESE_LUZ_PCT` | 60 % / 5 % | Detecção de luz acesa (presença) |
| `MAX_TENTATIVAS` / `TEMPO_BLOQUEIO_MS` | 3 / 30 s | Bloqueio por senha errada |
| `TEMPO_AUTO_TRANCAR_MS` | 10 s | A trava fecha sozinha |
| `AJUSTE_TEMPERATURA_C` | 0,0 | Correção depois de comparar com um termômetro de referência |
| `BETA_NTC`, `R_FIXO`, `R0_NTC` | 3950, 10 kΩ, 10 kΩ | Dados do NTC e do divisor |
| `RELE_ATIVO_ALTO` | `false` | Troque para `true` se o relé ligar sozinho ao iniciar |
| `MODO_INTERRUPCAO` | `FALLING` | Botão apertado liga o pino ao GND |
| `INTERVALO_TELEMETRIA_MS` | 5 s | Período da telemetria |

## 8. Problemas comuns

| Sintoma | Causa e solução |
|---|---|
| `Sketch too big` / `text section exceeds available space` | Partition Scheme errado. Use **Huge APP (3MB No OTA/1MB SPIFFS)** |
| Não conecta ao Wi-Fi | Rede de 5 GHz. Use uma rede de 2,4 GHz |
| Aedes e ThingsBoard não sobem juntos | As duas usam a porta 1883. Coloque o broker do Node-RED na 1884 |
| Relé liga sozinho ao iniciar | Seu módulo é ativo em nível alto: troque `RELE_ATIVO_ALTO` para `true` |
| Temperatura cai quando esquenta | Resistor fixo e NTC trocados no divisor (seção 5) |

## 9. Limitações conhecidas

- Protótipo de demonstração: a senha padrão é `1234` e o tráfego MQTT **não é criptografado**.
- O Bluetooth não exige PIN de pareamento. A proteção contra tentativa e erro é o bloqueio após 3 senhas erradas.
- O botão simula o sensor de inclinação SW-200D. Em uma instalação real, o sensor seria fixado na tampa ou na porta.
