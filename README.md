# DRONE_PROJETO_VIGIA

Projeto experimental de drone com controle de voo e telemetria no ESP32 DevKit V1, câmera ESP32-CAM e aplicativo de operação em Python. A arquitetura desejada conecta telemetria e vídeo por Wi-Fi ao aplicativo. O repositório ainda não implementa toda essa integração; o estado atual está detalhado em [arquitetura e comunicação](docs/arquitetura-e-protocolo.md). Este repositório não substitui revisão de engenharia, validação da montagem ou procedimentos de segurança e não contém uma sequência validada de voo.

## Componentes

- [`INTERFACE_PYTHON/`](INTERFACE_PYTHON/): interface gráfica, controle externo, câmera, gráficos e comunicação TCP.
- [`MetaDroneFirmware/`](MetaDroneFirmware/): firmware PlatformIO para `esp32doit-devkit-v1` (ESP32), organizado por aplicação, voo, conectividade, sensores e controle.
- [`docs/`](docs/): guias de configuração, arquitetura e limites conhecidos.

## Histórico e próximos passos

- [Histórico do desenvolvimento em 2026](2026/README.md)
- [Planejamento aberto para 2027](2027/README.md)

A interface Python deve receber telemetria e enviar setpoints ao DevKit V1 por TCP na porta `1244`, além de abrir o vídeo do ESP32-CAM em `http://<IP_DA_CAMERA>:81/stream`. Hoje `config.py` usa um único host para os dois endereços, e o firmware ativo não contém o servidor de câmera; esses pontos de integração ainda precisam ser implementados e validados.

## Requisitos e início rápido

É necessário Python 3 com Tk/Tcl, as dependências de [`INTERFACE_PYTHON/requirements.txt`](INTERFACE_PYTHON/requirements.txt), e PlatformIO para compilar o firmware.

```powershell
cd INTERFACE_PYTHON
py -m venv .venv
.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
python main.py
```

Firmware, a partir da raiz:

```sh
pio run -d MetaDroneFirmware -e esp32doit-devkit-v1
```

O firmware foi compilado com sucesso em uma cópia temporária usando PlatformIO Core 6.2.0 e o ambiente `esp32doit-devkit-v1`; a compilação não grava a placa. A instalação Python e a inicialização da interface não foram executadas. Não faça upload sem seguir procedimentos aprovados pela equipe e conferir o hardware real.

## Configuração e limites conhecidos

O host ESP32 pode ser definido por `META_DRONE_ESP_HOST` ou, por compatibilidade, `META_DRONE_ESP_IP`; o default no código deste ZIP é `172.21.118.132`. A interface usa `ferramentas/controle_precision.exe`, mantido porque é referenciado em `config.py`.

As pastas `INTERFACE_PYTHON/` e `MetaDroneFirmware/` foram substituídas pelos arquivos dos ZIPs da raiz. O ZIP do firmware inclui `.pio` e dependências/builds gerados; os caches e binários Python também foram mantidos. Apenas os diretórios administrativos `.git` embutidos em oito dependências PlatformIO foram retirados, para que o Git versionasse os arquivos das dependências em vez de criar referências a submódulos indisponíveis. Foi acrescentado `INTERFACE_PYTHON/requirements.txt` com as bibliotecas externas importadas pela interface. O firmware indica `esp32doit-devkit-v1`; confira a placa física antes de compilar ou gravar. Consulte [interface Python](docs/interface-python.md), [firmware](docs/firmware.md) e [arquitetura e protocolo](docs/arquitetura-e-protocolo.md).

Não foram executados testes Python, instalação da interface, inicialização, upload ou operação de hardware. A compilação PlatformIO do firmware foi executada em cópia temporária e passou.
