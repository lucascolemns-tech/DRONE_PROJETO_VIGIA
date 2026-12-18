# DRONE_PROJETO_VIGIA — planejamento aberto para 2027

## Objetivo

Dar continuidade ao que foi aprendido durante 2026: registrar decisões e versões com evidências, organizar o desenvolvimento por subsistema e avaliar as mudanças mecânicas e eletrônicas de forma gradual.

## Princípio técnico vigente

O firmware atual do repositório tem um único alvo PlatformIO: `esp32doit-devkit-v1` (ESP32 DevKit V1). O projeto atual não usa STM32. O papel futuro de uma placa ESP32-CAM precisa ser confirmado antes de tratá-la como parte da arquitetura ativa.

## Prioridade proposta: protótipos como referência e módulos próprios

Uma prioridade para 2027 é usar os módulos de prototipagem como modelos de referência para validar a integração, registrar requisitos e orientar o desenho de módulos próprios. Eles servem como etapa de estudo e comparação; não devem ser tratados automaticamente como a solução final.

O firmware atual contém drivers para o barômetro BMP180 e para o sensor MPU6500. Com esses componentes como referência inicial — sem tornar obrigatória a escolha final dos mesmos modelos — a equipe pode avaliar o desenvolvimento de placas próprias para o módulo barométrico e para o módulo MPU/IMU. A meta é investigar essa possibilidade e, **se houver tempo, recursos e validação técnica suficientes, tentar chegar a protótipos próprios até o fim de 2027**. Esse prazo é uma aspiração condicional, não uma entrega garantida.

Etapas sugeridas para a equipe priorizar:

1. registrar o módulo de prototipagem atual, suas interfaces e o que precisa ser mantido;
2. definir requisitos elétricos, mecânicos e de integração antes do desenho das placas;
3. selecionar os sensores e projetar versões próprias dos módulos de barômetro e MPU/IMU;
4. comparar cada placa própria com o módulo de referência em ensaios de bancada definidos pela equipe;
5. documentar revisões, medições, falhas e decisões antes de considerar integração no drone.

O modelo de sensor, esquema, pinagem, layout, critérios de aceitação e sequência de ensaios permanecem por definir pela equipe. Nenhum módulo próprio deve ser considerado validado apenas por funcionar em uma demonstração inicial.

## Frentes para priorização pela equipe

As frentes abaixo são áreas de planejamento, não tarefas concluídas nem compromissos com prazo.

| Item | Objetivo | Critério de conclusão | Responsável | Estado | Data-alvo |
| --- | --- | --- | --- | --- | --- |
| Firmware ESP32 | A definir pela equipe | A definir | A definir | A priorizar | — |
| Interface e comunicação Wi-Fi | A definir pela equipe | A definir | A definir | A priorizar | — |
| Integração da câmera | Confirmar se ESP32-CAM faz parte do escopo atual | Decisão e comportamento documentados | A definir | Pendente de decisão | — |
| Estrutura eletrônica e montagem | Revisar organização e documentação da integração | Critérios definidos pela equipe e evidências registradas | A definir | A priorizar | — |
| Módulos próprios de barômetro e MPU/IMU | Usar os módulos de prototipagem como referência e avaliar placas próprias | Requisitos definidos; protótipos comparados em bancada com evidências registradas | A definir | Prioridade proposta; condicionada à viabilidade | Até o fim de 2027, se viável |
| Impressão 3D | Comparar novas versões com critérios definidos pela equipe | Versão, alterações e avaliação documentadas | A definir | A priorizar | — |
| Validação e documentação | Separar testes de bancada, integração e testes com motores | Plano de validação aprovado e resultados registrados | A definir | A priorizar | — |

Use [o modelo de registro de iteração](planejamento/registro-de-iteracao.md) para anotar alterações sem misturar observações com resultados ainda não verificados.

## Validação e riscos

- **Bancada:** registrar objetivo, instrumentos, configuração observada e resultado. Não inferir segurança para voo a partir de uma compilação ou inspeção visual.
- **Integração:** descrever as versões exatas dos módulos envolvidos e as condições observadas. Pendências devem permanecer explícitas.
- **Motores e hélices:** exigem procedimento e área de ensaio definidos e aprovados pela equipe. Este documento não fornece instruções de ligação ou operação.
- **Estrutura impressa:** fotografias ajudam a comparar versões, mas não substituem critérios de resistência, inspeção ou validação mecânica.
- **Voabilidade:** não declare o drone pronto ou seguro para voo sem um processo de validação definido pela equipe e evidências correspondentes.

## Registro do ciclo

Preencha prioridades, responsáveis e datas somente quando a equipe decidir. Não registre planos como trabalho concluído. Atualize o estado com evidência e mantenha links para fontes, fotos e alterações relevantes.
