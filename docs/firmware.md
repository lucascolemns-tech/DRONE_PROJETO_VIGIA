# Desenvolvimento do firmware

O projeto usa PlatformIO com framework Arduino; a configuração está em `MetaDroneFirmware/platformio.ini`.

## Estrutura de subsistemas

- `src/ESP32/app/`: inicialização Arduino e composição dos módulos.
- `src/ESP32/flight/`: estado de voo, laço de controle e coordenação dos sensores.
- `src/ESP32/connectivity/`: Wi-Fi e interpretação dos comandos TCP.
- `src/ESP32/connectivity/tcp/`: servidor e transporte de rede.
- `src/ESP32/sensors/`: drivers de BMP, MPU e magnetômetro.
- `src/ESP32/control/`: ESC, PID e filtro de Kalman.
- `include/ESP32/`: parâmetros comuns da plataforma ESP32.

O ZIP não contém uma implementação STM32. Se essa placa continuar fazendo parte do produto, seu firmware precisa ser recuperado e mantido como alvo separado; esta reorganização não inventa esse código.

| Ambiente | Plataforma | Placa | Seleção de fontes indica |
| --- | --- | --- | --- |
| `esp32doit-devkit-v1` | `espressif32` | `esp32doit-devkit-v1` | firmware ESP32 com rede e controle |

O ambiente PlatformIO e `src/CHECARhardware.txt` identificam a placa como `DOIT ESP32 DEVKIT V1` (`esp32doit-devkit-v1`). Confira a revisão física da placa antes de gravar firmware.

As bibliotecas e flags estão declaradas no `platformio.ini`. Com PlatformIO instalado, os comandos de compilação esperados são:

```sh
pio run -d MetaDroneFirmware -e esp32doit-devkit-v1
```

O comando de compilação foi executado com sucesso em uma cópia temporária (PlatformIO Core 6.2.0, plataforma Espressif 32 9.0.0, framework Arduino ESP32 4.0.0). Nenhuma placa foi conectada ou gravada. O ambiente não declara um protocolo de upload específico; não conecte nem grave placas sem procedimentos aprovados e sem conferir a montagem real.

O ZIP contém uma árvore `.pio` de builds e dependências antigas, inclusive diretórios com nomes de placas diferentes do ambiente declarado. Esses arquivos foram mantidos porque a instrução foi importar todo o conteúdo do ZIP; o resultado não comprova que o firmware compile para a placa conectada.
