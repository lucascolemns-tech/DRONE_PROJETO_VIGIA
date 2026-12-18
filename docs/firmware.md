# Desenvolvimento do firmware

O projeto usa PlatformIO com framework Arduino; a configuração está em `MetaDroneFirmware/platformio.ini`.

| Ambiente | Plataforma | Placa | Seleção de fontes indica |
| --- | --- | --- | --- |
| `esp32doit-devkit-v1` | `espressif32` | `esp32doit-devkit-v1` | firmware ESP32 com rede e controle |

Há uma divergência a confirmar com a equipe: o ambiente ESP está configurado como `esp32cam`, enquanto `src/CHECARhardware.txt` identifica o hardware ESP como `DOIT ESP32 DEVKIT V1`. A documentação não resolve qual placa física está em uso.

As bibliotecas e flags estão declaradas no `platformio.ini`. Com PlatformIO instalado, os comandos de compilação esperados são:

```sh
pio run -d MetaDroneFirmware -e esp32doit-devkit-v1
```

O comando não foi executado. O ambiente não declara um protocolo de upload específico. Não conecte nem grave placas sem procedimentos aprovados e sem conferir a montagem real.

O ZIP contém uma árvore `.pio` de builds e dependências antigas, inclusive diretórios com nomes de placas diferentes do ambiente declarado. Esses arquivos foram mantidos porque a instrução foi importar todo o conteúdo do ZIP; o resultado não comprova que o firmware compile para a placa conectada.
