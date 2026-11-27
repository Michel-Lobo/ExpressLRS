# Rádio controle ELRS com um único ESP32-S3 Super Mini

Firmware ExpressLRS modificado para que **o mesmo ESP32-S3** faça:

- a leitura dos joysticks (ADC) e das chaves/botões;
- o enlace de rádio ELRS 2,4 GHz com o módulo **E28-2G4M27SX** (SX1281 + PA/LNA, até 250 mW neste layout).

Não há rádio EdgeTX nem protocolo CRSF/PPM no meio: um novo "handset" (`AnalogHandset`)
gera os canais direto a partir dos pinos e entrega ao código normal de TX do ELRS.

> O ESP32-S3 não tem rádio LoRa/FLRC: o **módulo SX128x é obrigatório**. O rádio do drone
> deve ser um receptor ELRS 2,4 GHz comum, com firmware de versão compatível (4.x).

## Ligações

A Super Mini expõe 15 GPIOs (1–13, 43, 44). Rádio (9) + joysticks (4) = 13, então as **4 chaves
usam só 2 pinos**: cada pino analógico lê 2 chaves por um divisor de resistores.

| GPIO Super Mini | Função | Observação |
|---|---|---|
| 1  | Roll  → CH1 | stick direito, eixo X (modo 2) |
| 2  | Pitch → CH2 | stick direito, eixo Y |
| 3  | Throttle → CH3 | stick esquerdo, eixo Y |
| 4  | Yaw → CH4 | stick esquerdo, eixo X |
| 5  | Chave 1 (**ARM**, CH5) + Chave 2 (CH6) | divisor, ver abaixo |
| 6  | Chave 3 (CH7) + Chave 4 (CH8) | divisor, ver abaixo |
| 12 | E28 SCK | |
| 13 | E28 MISO | |
| 11 | E28 MOSI | |
| 10 | E28 NSS | |
| 9  | E28 BUSY | |
| 8  | E28 DIO1 | |
| 44 | E28 NRESET | |
| 7  | E28 TXEN | |
| 43 | E28 RXEN | |
| 0  | Botão BOOT da placa | 3 toques = bind, segurar ~2 s = WiFi |
| 48 | LED RGB da placa | status do ELRS |

### Chaves (2 por pino)

Use chaves liga/desliga simples (SPST; numa chave de alavanca de 3 terminais use o central + um lateral).
Para cada pino (5 e 6):

```
3V3 ──[10k]──┬──────────────── GPIO5 (ou GPIO6)
             │
             ├──[6k8]──/ ──── GND    chave A  (GPIO5: ARM/CH5   GPIO6: CH7)
             │
             └──[12k]──/ ──── GND    chave B  (GPIO5: CH6       GPIO6: CH8)
```

Níveis esperados: nenhuma ≈ 3,3 V · só B ≈ 1,8 V · só A ≈ 1,3 V · A+B ≈ 1,0 V.
Os limiares (`handset_sw_ladder_mv`) foram verificados com resistores de 5% e ±3% na alimentação;
com 1% sobra ainda mais folga. Um capacitor de 100 nF do pino ao GND ajuda contra ruído do rádio.

Cuidados de hardware:

- **Alimente os potenciômetros dos joysticks com 3V3, nunca 5V** (o ADC aceita no máximo ~3,1 V).
- Só use GPIO1–10 para entradas analógicas (ADC1). O ADC2 não funciona com o WiFi ligado.
- O **E28-2G4M27SX puxa ~500 mA nos picos**. O regulador da Super Mini não aguenta: use um
  regulador 3,3 V separado para o módulo (≥ 800 mA), com capacitor de 220–470 µF perto do módulo,
  e GND comum com o ESP32.
- Use sempre antena no módulo antes de transmitir.
- Se os seus joysticks voltam sozinhos para o centro também no throttle (tipo KY-023), o centro
  do stick será 50% de acelerador. Para drone sem altitude hold, prefira um gimbal de throttle sem mola.

## Configuração no layout (sem recompilar a lógica)

Arquivo: [supermini_s3_e28_27sx.json](src/targets/layouts/supermini_s3_e28_27sx.json).

| Chave | Significado |
|---|---|
| `handset_adc` | Pinos ADC. Os 4 primeiros são CH1–CH4 (ordem AETR). Pinos extras (potenciômetros, chave de 3 posições com divisor resistivo) entram depois das chaves. |
| `handset_adc_invert` | Bitmask: bit N inverte `handset_adc[N]`. Ex.: inverter pitch e yaw = `0b1010` = `10`. |
| `handset_adc_linear` | Bitmask: eixos mapeados min→max sem ponto central. Padrão `4` (só throttle). |
| `handset_sw` | Pinos digitais de chaves/botões (ativo em GND). Vêm primeiro; a primeira chave de todas é sempre o ARM (CH5). Não usado neste layout. |
| `handset_sw_ladder` | Pinos ADC com 2 chaves cada (divisor acima): chave A, depois B. |
| `handset_sw_ladder_mv` | Limiares em mV: `[nenhuma/B, B/A, A/A+B]`. |
| `handset_sw_toggle` | Bitmask: botão momentâneo que alterna liga/desliga a cada toque. Não use no ARM. |

O layout também pode ser editado depois pela interface web do ELRS (modo WiFi → *Hardware Layout*).

## Compilar e gravar

Requer PlatformIO (já instalado em `~/.platformio`).

1. Defina a frase de bind em [user_defines.txt](src/user_defines.txt) (a mesma do receptor):
   ```
   -DMY_BINDING_PHRASE="minha frase secreta"
   ```
2. Ligue a Super Mini pela USB e grave:
   ```bash
   cd src
   ~/.platformio/penv/bin/pio run -e SuperMini_S3_E28_27SX_TX_via_UART -t upload
   ```
   Se não gravar, segure BOOT, aperte RESET, solte BOOT e tente de novo.
3. Atualizações seguintes podem ser por WiFi: segure BOOT ~2 s, conecte na rede
   `ExpressLRS TX` (senha `expresslrs`) e use o ambiente `..._via_WIFI` ou a página http://10.0.0.1.

## Calibração dos joysticks

Acontece **automaticamente na primeira vez** (enquanto não houver calibração salva, o rádio não transmite):

1. Mova os dois sticks até os batentes, em círculos, várias vezes.
2. Solte os sticks no centro (throttle onde quiser) e não toque por ~2 s.
3. Pronto: a calibração é salva na flash (NVS) e o rádio começa a transmitir.

Para **recalibrar**: ligue o rádio e, nos primeiros 5 s, segure **os dois sticks em um canto
qualquer** (os 4 eixos no batente) por 1 s, com o ARM desligado. Depois repita os passos 1–3.
Se não terminar em 60 s, a calibração anterior é mantida.

## Segurança de arme

- O rádio **nunca liga armado**: se a chave ARM (chave A do GPIO5) estiver ligada ao energizar, CH5 fica baixo até
  você desligá-la uma vez.
- Durante a calibração o rádio para de transmitir → o receptor entra em failsafe.

## No drone (Betaflight/INAV)

- Receptor: Serial RX, protocolo CRSF; mapa de canais **AETR**.
- Modo ARM em AUX1 (CH5), faixa alta. Chaves 2–4 em AUX2–AUX4 (CH6–CH8), ex.: modo de voo, beeper, turtle.
- Ajuste fino de expo/rates no próprio Betaflight. A saída do rádio vai de 988 a 2012 µs;
  confira na aba *Receiver* se min/centro/máx estão em ~1000/1500/2000.

## O que foi alterado no ExpressLRS

- [AnalogHandset.h](src/lib/Handset/AnalogHandset.h) / [AnalogHandset.cpp](src/lib/Handset/AnalogHandset.cpp): leitura ADC com filtro, calibração, zona morta, chaves digitais ou em divisor resistivo com debounce, trava de arme.
- [devHandset.cpp](src/lib/Handset/devHandset.cpp): usa o `AnalogHandset` quando o layout tem `handset_adc`.
- [hardware.h](src/include/hardware.h) e [hardware.cpp](src/lib/OPTIONS/hardware.cpp): novas chaves `handset_*` do layout.
- [config.cpp](src/lib/CONFIG/config.cpp): com handset analógico, segurar o botão liga o WiFi (não há rádio externo para isso).
- [esp32s3-tx.ini](src/targets/esp32s3-tx.ini) e [UnifiedConfiguration.py](src/python/UnifiedConfiguration.py): ambiente `SuperMini_S3_E28_27SX_*` que embutem o layout local, com flash de 4 MB.
