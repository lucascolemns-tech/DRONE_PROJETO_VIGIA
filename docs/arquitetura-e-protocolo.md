# Arquitetura e comunicação

## Fluxo

1. `INTERFACE_PYTHON` envia linhas ASCII por TCP ao ESP32 na porta `1244`.
2. O firmware ESP32 executa os módulos de controle/sensores selecionados em `platformio.ini`; este ZIP não contém firmware STM32 nem módulos `COMM_STM`.
3. O ESP32 envia telemetria CSV pelo cliente TCP e o código da interface configura vídeo HTTP na porta `81`, caminho `/stream`.

O ambiente PlatformIO atual é `esp32doit-devkit-v1`. Confira a placa física e as conexões documentadas no código antes de qualquer uso; este guia não certifica a montagem real.

## Comandos TCP da interface

O cliente `nucleo/comm_WiFi.py` implementa comandos ASCII terminados por LF (`\n`):

- `roll,pitch,yaw,throttle`;
- `PID,kp,ki,kd`;
- `REF,tipo,amplitude,periodo,offset`, com tipo `CONST`, `SENO`, `QUAD` ou `TRI`;
- `REF_OFF`;
- `CAL_MAG`.

As faixas aceitas são verificadas no próprio cliente. Esta seção registra o formato do código atual; não recomenda enviar comandos a hardware.

## Telemetria CSV

`nucleo/telemetria.py` aceita frames de 15 campos. Na ordem atual: ângulos X/Y/Z; altitude; velocidade; temperatura; motores 1–4; indicador de sistema pronto; indicador de link válido; estado de voo; estado do magnetômetro; progresso do magnetômetro.

O parser não aceita o formato legado de 10 campos neste snapshot. Preserve a ordem e a contagem compatíveis entre firmware e interface ao alterar o formato.
