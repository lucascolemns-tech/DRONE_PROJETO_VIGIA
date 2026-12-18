# Arquitetura e comunicação

## Arquitetura desejada pela equipe

O sistema não usa STM32. A arquitetura funcional descrita pela equipe usa dois dispositivos ESP32 com papéis distintos e um aplicativo Python como estação de operação:

```mermaid
flowchart LR
    G[Controle manual] --> APP[Aplicativo Python<br/>vídeo, telemetria e modos de operação]
    CAM[ESP32-CAM<br/>captura e stream de vídeo] -->|Wi-Fi / HTTP MJPEG :81| APP
    APP -->|Wi-Fi / TCP :1244<br/>setpoints e comandos| FC[ESP32 DevKit V1<br/>controle de voo e sensores]
    FC -->|Wi-Fi / TCP :1244<br/>telemetria CSV| APP
    APP -. proposta: vídeo para rastreamento de pessoa .-> IA[Modelo de IA proposto<br/>runtime e integração a definir]
    IA -. comandos de acompanhamento a validar .-> APP
```

- **ESP32 DevKit V1:** alvo atual de firmware PlatformIO para controle de voo, ESCs, sensores e telemetria. O código declara drivers de BMP180, MPU6500 e HMC5883L.
- **ESP32-CAM:** dispositivo planejado para capturar e disponibilizar o vídeo. O histórico do repositório contém um servidor MJPEG em `:81/stream`, mas os fontes ativos de `MetaDroneFirmware/src/ESP32/` não incluem esse servidor.
- **Aplicativo Python:** estação que deve manter acesso aos dois fluxos, exibir telemetria e vídeo e coordenar as entradas manual e assistida por IA.
- **Controle manual:** controle físico lido pelo executável `controle_precision.exe`; o código Python mapeia os eixos e envia setpoints ao DevKit V1.
- **Acompanhamento por IA:** proposta da equipe para analisar o vídeo, localizar uma pessoa e gerar comandos de acompanhamento. O repositório não contém o modelo nem a integração dessa função.

## Implementado e pendente no checkout atual

| Parte | Evidência no repositório | Estado |
| --- | --- | --- |
| DevKit V1 e firmware | `platformio.ini` tem o ambiente `esp32doit-devkit-v1`; os fontes ativos ficam em `src/ESP32/`. | Alvo de firmware presente. A compilação foi registrada no README da raiz; isso não valida operação em hardware. |
| Telemetria e comandos | `ESPCom` usa TCP `1244`, envia setpoints e interpreta linhas CSV de telemetria. | Caminho de software presente; integração de rede/hardware não foi validada nesta documentação. |
| Aplicativo Python | `app.py` coordena recepção de telemetria, execução do leitor de controle e janelas de operação. | Estrutura presente. |
| Vídeo | `camera.py` usa OpenCV `VideoCapture`; `config.py` monta `http://<host>:81/stream`. | Cliente presente, mas o botão de câmera começa desabilitado e o firmware ativo não inclui servidor ESP32-CAM. |
| Endereços Wi-Fi | `config.py` usa `ESP_IP` tanto para TCP quanto para `CAMERA_URL`. | Usa um host só. Se DevKit e câmera tiverem IPs distintos, a configuração precisa separar os endpoints. |
| Controle manual | `ControleHardware` lê quatro eixos do executável e o loop de `app.py` envia setpoints. O botão “controle manual” em `tabs/operacao.py` está desabilitado e seu callback não executa ação. | Leitura/mapeamento estão no código; seleção e fluxo manual da interface ainda estão incompletos. |
| IA de acompanhamento | Não foram encontrados pesos, runtime de inferência ou código de detecção/rastreamento no checkout. | Modelo informado pela equipe como proposto; identidade, local de inferência e integração pendentes de registro. |

O histórico confirma o trabalho anterior com ESP32-CAM para vídeo. A descrição de como a câmera e o DevKit devem trabalhar juntos acima registra a arquitetura-alvo informada pela equipe, não afirma que a integração atual já funciona.

## Rede e formatos existentes

O cliente `nucleo/comm_WiFi.py` usa TCP na porta `1244`. As linhas de comando ASCII terminam em LF (`\n`):

- `roll,pitch,yaw,throttle`;
- `PID,kp,ki,kd`;
- `REF,tipo,amplitude,periodo,offset`, com tipo `CONST`, `SENO`, `QUAD` ou `TRI`;
- `REF_OFF`;
- `CAL_MAG`.

O cliente de câmera usa o endereço HTTP configurado em `CAMERA_URL`, atualmente com porta `81` e caminho `/stream`. Esse endereço corresponde ao servidor MJPEG do código histórico do ESP32-CAM; o servidor não está nos fontes ativos do firmware.

`nucleo/telemetria.py` aceita frames CSV de 15 campos, na ordem: ângulos X/Y/Z; altitude; velocidade; temperatura; motores 1–4; indicador de sistema pronto; indicador de link válido; estado de voo; estado do magnetômetro; progresso do magnetômetro. Preserve a ordem e a contagem ao alterar o protocolo.

## Modos de operação pretendidos

1. **Manual:** o operador usa um controle; o aplicativo lê os eixos, converte-os em roll/pitch/yaw/throttle e transmite setpoints ao DevKit V1.
2. **Assistido por câmera/IA:** o aplicativo recebe o stream, executa ou coordena o modelo proposto e transforma resultados de rastreamento em comandos autorizados pelo operador.
3. **Telemetria:** o aplicativo acompanha o estado enviado pelo DevKit V1 em ambos os modos.

O modelo de IA, as regras para escolher/alocar o modo de controle, a prioridade entre IA e controle manual, a tomada de controle pelo operador e o comportamento quando vídeo ou telemetria falham ainda precisam ser especificados e validados. Não envie comandos de acompanhamento automaticamente sem esses requisitos.

## Limites

Este guia registra o relato da equipe e o estado observável do código. Ele não certifica pinagem, faixa de rádio, segurança mecânica, controle de motores, rastreamento de pessoas ou aptidão para voo. Não use imagens, compilação ou o recebimento de telemetria como validação de segurança.
