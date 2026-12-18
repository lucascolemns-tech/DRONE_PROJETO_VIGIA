# DRONE_PROJETO_VIGIA — histórico de 2026

## Resumo

Este registro reúne a evolução documentada do drone durante 2026: decisões de arquitetura, protótipos eletrônicos e revisões visuais da estrutura impressa. A ordem das fotos é aproximada e não representa datas confirmadas de fabricação.

As afirmações abaixo distinguem três tipos de evidência:

- **Histórico do repositório:** confirmado por arquivos e commits.
- **Relato da equipe:** contexto fornecido pela equipe nesta tarefa.
- **Observação visual:** descrição do que aparece nas imagens, sem inferir funcionamento ou desempenho.

## Fases do projeto

### Conceito inicial: dois microcontroladores

**Relato da equipe:** a proposta inicial dividia as funções entre um STM32 como CPU principal e um ESP32 dedicado à comunicação Wi-Fi.

**Histórico do repositório:** uma versão registrada em 13 de outubro de 2026 tinha ambientes PlatformIO `blackpill_f411ce` e `esp32cam`, entradas `mainSTM32.cpp` e `mainESP32.cpp`, e módulos `COMM_STM` e `COMM_ESP`. Isso confirma que havia código para os dois alvos naquela versão; não comprova, por si só, que a montagem operou ou voou com ambos.

![Placa com microcontrolador ST usada como referência histórica; o modelo exato precisa ser confirmado.](imagens/placa-com-microcontrolador-st.png)

*Observação visual: placa com componente principal da ST. O modelo exato não é identificado somente pela foto.*

### Protótipos eletrônicos e mecânicos

As imagens mostram montagens de bancada com fiação, placas, motores, hélice, ESC e estruturas impressas. O relato da equipe descreve as primeiras impressões como falhas e as versões posteriores como mais evoluídas. As fotos permitem observar mudanças de forma e integração, mas não permitem confirmar resistência, medidas, material, parâmetros de impressão ou aptidão para voo.

![Protótipo montado com braços, motores e eletrônica de bancada.](imagens/prototipo-drone-integrado.png)

*Observação visual: conjunto de quatro braços com motores, fiação e placas montadas no corpo central. Não é evidência de teste de voo.*

![Estrutura impressa com componentes e eletrônica em montagem de bancada.](imagens/estrutura-inicial-com-eletronica.png)

*Observação visual: estrutura aberta com placas e fiação expostas; a posição desta foto na sequência de fabricação não está confirmada.*

![Motor e hélice apresentados separadamente.](imagens/motor-e-helice.png)

*Observação visual: motor e hélice fotografados fora do conjunto. Uma segunda cópia idêntica desta imagem foi identificada e não foi duplicada na galeria.*

![Placa de protótipo artesanal com trilhas e pontos de solda visíveis.](imagens/placa-prototipo-artesanal.png)

*Observação visual: placa com acabamento artesanal aparente. A função e os resultados elétricos não foram confirmados.*

![ESC, cabos e conector fotografados junto de parte de uma hélice.](imagens/esc-motor-e-cabos.png)

*Observação visual: conjunto de ESC e cabos; não é possível confirmar especificações ou resultado de ensaio pela foto.*

![Estrutura impressa e componentes eletrônicos organizados para comparação.](imagens/estrutura-e-componentes.png)

*Observação visual: estrutura com braços impressos junto de placas e outros componentes. A folha ao fundo é parte do cenário da foto, não uma fonte de instruções deste documento.*

![Chassi impresso de quatro braços fotografado sem eletrônica instalada.](imagens/chassi-impresso.png)

*Observação visual: chassi de quatro braços com corpo central e aberturas. Não há informação suficiente para datar esta versão ou avaliar sua resistência.*

### Mudança de arquitetura

**Relato da equipe:** a arquitetura desejada deixou de usar STM32 e passou a separar dois papéis entre dispositivos ESP32: o DevKit V1 controla o drone e fornece telemetria; o ESP32-CAM fornece vídeo. O aplicativo Python deve conectar-se aos dois por Wi-Fi. Assim, a mudança elimina o STM32, mas não significa que câmera e controlador sejam o mesmo dispositivo.

**Histórico atual do repositório:** `MetaDroneFirmware/platformio.ini` declara um único alvo de controle, `esp32doit-devkit-v1`, e os fontes ativos estão em `MetaDroneFirmware/src/ESP32/`. O projeto atual não utiliza STM32.

O ESP32-CAM tem papel definido no projeto: fornecer o stream de vídeo para o aplicativo Python. O histórico Git contém código de servidor MJPEG para ESP32-CAM, e a interface atual mantém cliente OpenCV e URL `:81/stream`. Contudo, esse servidor não está na árvore ativa do firmware, e `config.py` ainda usa o mesmo endereço para câmera e DevKit. Portanto, a função pretendida está clara, mas a integração atual entre os dois endpoints ainda está pendente.

## Software relacionado

- [`INTERFACE_PYTHON/`](../INTERFACE_PYTHON/): interface, controle externo, telemetria e configuração da URL de câmera.
- [`MetaDroneFirmware/`](../MetaDroneFirmware/): firmware PlatformIO com alvo ativo `esp32doit-devkit-v1` e módulos organizados por subsistema.
- [`docs/arquitetura-e-protocolo.md`](../docs/arquitetura-e-protocolo.md): arquitetura e protocolo observados no código atual.

Esta documentação registra a trajetória; ela não altera o firmware nem valida o hardware.

## Estado ao fim do registro

| Situação | Registro |
| --- | --- |
| Documentado | O firmware ativo tem alvo ESP32 `esp32doit-devkit-v1`; o histórico Git contém uma fase anterior com alvos ESP32 e STM32. |
| Documentado | A arquitetura informada pela equipe usa o ESP32-CAM para vídeo e o DevKit V1 para controle/telemetria, conectados ao aplicativo Python por Wi-Fi. |
| Em andamento/pendente | O aplicativo mantém o cliente de câmera, mas o firmware ativo não contém o servidor ESP32-CAM e a configuração usa um único IP para ambos. |
| Em andamento/pendente | O código de leitura de controle e envio de setpoints existe; o botão manual na interface está desabilitado e sem ação. |
| Proposto, não implementado no checkout | Acompanhamento de pessoa a partir de um modelo de IA informado pela equipe; não há modelo ou integração no repositório. |
| A confirmar | Datas, versões dos modelos de impressão e ordem exata das fotografias. |
| Não validado por estas evidências | Funcionamento elétrico, estabilidade mecânica, testes com motores, integração da câmera e voo. |

A compilação do alvo ESP32 foi registrada como aprovada no README da raiz. Isso é uma verificação de compilação, não uma validação funcional ou de segurança para voo.

## Imagens não incluídas

- A segunda cópia idêntica da foto do motor e da hélice foi omitida; a imagem preservada é `imagens/motor-e-helice.png`.
- A imagem de cartão de visita/design gráfico foi omitida por não apresentar relação visível com o drone.
