#include "INTERNET_ESP.h"
#include <errno.h>
#include <string.h>
#include <lwip/sockets.h>

// Ajustar conforme necessidade
// Construtor: define rede/senha Wi-Fi, IP fixo (deve bater com a interface TCP),
// gateway, máscara de sub-rede e a porta do servidor TCP.
INTERNET_ESP_H::INTERNET_ESP_H()
     : rede("Colem"),          
      pass("lucas2007"),       
      local_IP(172, 21, 118, 132), // deve corresponder ao IP usado pela interface TCP
      gateway(172, 21, 118, 221),
      subnet(255, 255, 255, 0),
      server(SERVER_PORT)
{}

// Inicializa o Wi-Fi em modo estação (STA), com IP fixo e reconexão automática.
// Espera até 10 segundos pela conexão e, se conectar, inicia o servidor TCP.
void INTERNET_ESP_H::internet_init() 
{
  WiFi.mode(WIFI_STA); // modo cliente (conecta em um roteador)
  WiFi.setSleep(false); // desativa modo de economia de energia (reduz latência)
  WiFi.setAutoReconnect(true); // tenta reconectar automaticamente
  if (!WiFi.config(local_IP, gateway, subnet)) // aplica IP fixo; se falhar, aborta
  {
    return;
  }

  WiFi.begin(rede, pass);          // inicia a conexão

  // Aguarda a conexão por no máximo 10 s, sem travar totalmente o código
  unsigned long comeco = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - comeco < 10000)
      delay(100); 
  
  wifiConectado = WiFi.status() == WL_CONNECTED;
  if (wifiConectado)
  {
    server.begin(); // só abre o servidor TCP se o Wi-Fi conectou
  }

  tempoRetryWifi = millis(); // marca o instante para as próximas tentativas
}

// retorna verdadeiro somente se o Wi-Fi está conectado E existe um cliente TCP ativo.
bool INTERNET_ESP_H::internet_conectado() 
{
    return WiFi.status() == WL_CONNECTED && clienteAtivo;
}

// mantém a conexão: reinicia o servidor quando o Wi-Fi volta e limpa o estado do cliente quando o Wi-Fi cai. Tenta reconectar a cada 5 segundos.
void INTERNET_ESP_H::internet_manterConexao()
{
  bool conectado = WiFi.status() == WL_CONNECTED;
  if (conectado)
  {
    if (!wifiConectado) // Wi-Fi acabou de voltar: reinicia o servidor
    {
      wifiConectado = true;
      server.begin();
    }
    return;
  }

  if (wifiConectado) // Wi-Fi acabou de cair: zera todo o estado de TCP/TX
  {
    wifiConectado = false;
    cliente.stop();
    clienteAtivo = false;
    linhaIdx = 0;
    descartarLinha = false;
    tamanhoTx = 0;
    offsetTx = 0;
    linhasTxAcumuladas = 0;
    txPronto = false;
    tempoUltimoProgressoTx = 0;
  }

  // Tenta reconectar a cada 5 segundos enquanto estiver desconectado
  if (millis() - tempoRetryWifi >= 5000)
  {
    tempoRetryWifi = millis();
    WiFi.reconnect();
  }
}

/* 
função de manutenção chamada no loop principal:
- garante a conexão Wi-Fi,
- tenta enviar dados pendentes sem bloquear,
- aceita novos clientes TCP (substituindo o antigo, se necessário),
- detecta clientes que desconectaram.
 */
void INTERNET_ESP_H::internet_verificarCliente() 
{
  internet_manterConexao();
  if (WiFi.status() != WL_CONNECTED)
    return;

  // envia bytes TCP pendentes sem bloquear o loop de UART/controle de voo
  internet_tentarEnviar();

  // aceita uma nova conexão mesmo que o cliente antigo ainda pareça conectado
  // (conexão "meio aberta"). Sem isso, a telemetria continuaria indo para o cliente antigo.
  if (server.hasClient())
  {
    WiFiClient novoCliente = server.available();
    if (!novoCliente)
      return;

    // Se o cliente atual está ativo e recebeu dados há pouco (<= 1 s), recusa o novo
    if (clienteAtivo && cliente.connected() && millis() - ultimoRxTcpMs <= 1000)
    {
      novoCliente.stop();
      return;
    }

    // Substitui o cliente antigo pelo novo e reseta o estado de envio/recepção
    cliente.stop();
    cliente = novoCliente;
    cliente.setNoDelay(true);    // desativa o algoritmo de Nagle (envia pacotes logo)
    clienteAtivo = true;
    linhaIdx = 0;
    descartarLinha = false;
    tamanhoTx = 0;
    offsetTx = 0;
    linhasTxAcumuladas = 0;
    txPronto = false;
    tempoUltimoProgressoTx = 0;
    ultimoRxTcpMs = millis();
    ++idSessao;                  // identifica uma nova sessão de cliente
    return;
  }

  // Se o cliente ativo caiu, limpa o estado
  if (clienteAtivo && !cliente.connected())
  {
    cliente.stop();
    clienteAtivo = false;
    linhaIdx = 0;
    descartarLinha = false;
    tamanhoTx = 0;
    offsetTx = 0;
    linhasTxAcumuladas = 0;
    txPronto = false;
    tempoUltimoProgressoTx = 0;
  }
}

// Adiciona uma linha de texto ao buffer de transmissão.
// As linhas são agrupadas em pares e só são enviadas quando há 2 linhas prontas,
// para evitar muitos envios pequenos que enchem a fila do socket do ESP32.
void INTERNET_ESP_H::internet_enviar(const char* dados) 
{
  if (!internet_conectado() || dados == nullptr)
    return;

  size_t tamanho = strlen(dados);
  // Linha grande demais para o buffer: derruba a conexão para evitar corrupção
  if (tamanho + 1 > sizeof(bufferTx) / 2)
  {
    cliente.stop();
    clienteAtivo = false;
    tamanhoTx = 0;
    offsetTx = 0;
    linhasTxAcumuladas = 0;
    txPronto = false;
    tempoUltimoProgressoTx = 0;
    return;
  }

  // Envia primeiro o lote anterior, se ainda estiver parcial.
  // Nunca coloca uma nova linha atrás de um frame TCP incompleto.
  if (txPronto)
  {
    internet_tentarEnviar();
    if (txPronto)
      return;
  }

  // Se a nova linha não cabe no buffer, descarta o que estava acumulado
  const size_t tamanhoLinha = tamanho + 1;  // +1 pelo '\n'
  if (tamanhoTx + tamanhoLinha > sizeof(bufferTx))
  {
    tamanhoTx = 0;
    offsetTx = 0;
    linhasTxAcumuladas = 0;
  }
  // Copia a linha no buffer, seguida de '\n'
  memcpy(bufferTx + tamanhoTx, dados, tamanho);
  bufferTx[tamanhoTx + tamanho] = '\n';
  tamanhoTx += tamanhoLinha;

  // Ao acumular 2 linhas, marca o lote como pronto e tenta enviar
  if (++linhasTxAcumuladas >= 2)
  {
    linhasTxAcumuladas = 0;
    offsetTx = 0;
    txPronto = true;
    tempoUltimoProgressoTx = millis();
    internet_tentarEnviar();
  }
}

// Envia de forma não bloqueante os bytes pendentes do lote pronto.
// Se o envio travar por mais de 750 ms, considera o cliente perdido e desconecta.
void INTERNET_ESP_H::internet_tentarEnviar()
{
  if (!clienteAtivo || !txPronto || tamanhoTx <= offsetTx)
    return;

  // Timeout: nenhum progresso no envio por 750 ms -> derruba o cliente
  if (millis() - tempoUltimoProgressoTx > 750)
  {
    cliente.stop();
    clienteAtivo = false;
    tamanhoTx = 0;
    offsetTx = 0;
    linhasTxAcumuladas = 0;
    txPronto = false;
    tempoUltimoProgressoTx = 0;
    return;
  }

  // Obtém o descritor do socket; se inválido, desconecta
  const int socketFd = cliente.fd();
  if (socketFd < 0)
  {
    cliente.stop();
    clienteAtivo = false;
    tamanhoTx = 0;
    offsetTx = 0;
    linhasTxAcumuladas = 0;
    txPronto = false;
    tempoUltimoProgressoTx = 0;
    return;
  }

  // Envia o restante do lote sem bloquear (MSG_DONTWAIT)
  const size_t restante = tamanhoTx - offsetTx;
  const int enviados = send(socketFd, bufferTx + offsetTx, restante, MSG_DONTWAIT);
  if (enviados > 0)
  {
    offsetTx += static_cast<size_t>(enviados);
    tempoUltimoProgressoTx = millis();
    bytesTransmitidos += static_cast<uint32_t>(enviados);
    // Lote enviado por completo: limpa o buffer
    if (offsetTx == tamanhoTx)
    {
      tamanhoTx = 0;
      offsetTx = 0;
      txPronto = false;
      tempoUltimoProgressoTx = 0;
    }
    return;
  }

  // tratamento de erros do send()
  const int erroEnvio = enviados < 0 ? errno : 0;
  // Buffer do socket cheio: não é erro, tenta de novo depois
  if (enviados < 0 && (erroEnvio == EAGAIN || erroEnvio == EWOULDBLOCK))
  {
    ++txWouldBlock;
    return;
  }
  // Interrompido por sinal: tenta de novo depois
  if (enviados < 0 && erroEnvio == EINTR)
    return;

  // Erro real ou conexão fechada pelo outro lado: desconecta e limpa o estado
  if (enviados == 0 || enviados < 0)
  {
    cliente.stop();
    clienteAtivo = false;
    tamanhoTx = 0;
    offsetTx = 0;
    linhasTxAcumuladas = 0;
    txPronto = false;
    tempoUltimoProgressoTx = 0;
  }
}

// Envia um float diretamente pelo cliente, seguido de '\n'.
// Observação: não passa pelo buffer de lotes usado por internet_enviar(const char*).
void INTERNET_ESP_H::internet_enviar(float dados)
{
  if (internet_conectado()) 
    cliente.printf("%f\n", dados);
}

// Envia dois floats separados por vírgula, seguidos de '\n'.
// Observação: envio direto, sem buffer.
void INTERNET_ESP_H::internet_enviar(float dados1, float dados2) 
{
  if (internet_conectado()) 
    cliente.printf("%f,%f\n", dados1, dados2);
}

// Envia três floats separados por ';' (formato usado para gx;gy;gz), seguidos de '\n'.
// Observação: envio direto, sem buffer.
void INTERNET_ESP_H::internet_enviar(float gx, float gy, float gz) 
{
  if (internet_conectado())
    cliente.printf("%f;%f;%f;\n",gx,gy,gz);
}

// Lê os bytes recebidos do cliente e monta uma linha completa (terminada em '\n').
// Retorna a linha quando completa, ou uma String vazia se ainda não houver linha pronta.
// Caracteres '\r' são ignorados. Linhas maiores que o buffer são descartadas.
String INTERNET_ESP_H::internet_receber() 
{
  while (internet_conectado() && cliente.available())
  {
    char caractere = (char)cliente.read();
    ++bytesRecebidos;
    ultimoRxTcpMs = millis();      // marca o último instante em que chegou dado

    // Fim de linha
    if (caractere == '\n')
    {
      // Se a linha estava sendo descartada (muito longa), ignora e retorna vazio
      if (descartarLinha)
      {
        descartarLinha = false;
        linhaIdx = 0;
        return "";
      }

      // Fecha a string C e devolve a linha como String
      linhaRx[linhaIdx] = '\0';
      String linha(linhaRx);
      linhaIdx = 0;
      return linha;
    }

    // Ignora '\r' e qualquer caractere enquanto a linha está sendo descartada
    if (caractere == '\r' || descartarLinha)
      continue;

    // Guarda o caractere se ainda há espaço no buffer
    if (linhaIdx < sizeof(linhaRx) - 1)
      linhaRx[linhaIdx++] = caractere;
    else
    {
      // Buffer cheio: começa a descartar a linha atual até o próximo '\n'
      linhaIdx = 0;
      descartarLinha = true;
      ++linhasDescartadas;
    }
  }

  return "";
}