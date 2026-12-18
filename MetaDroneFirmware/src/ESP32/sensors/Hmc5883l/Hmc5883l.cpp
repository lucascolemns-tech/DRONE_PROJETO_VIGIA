#include "Hmc5883l.h"
#include <EEPROM.h>
#include <math.h>
#include <stddef.h>
#include <string.h>
#include <Wire.h>

namespace //diferencia váriaveis, evita que sejam sobrescritas
{
//parâmetros do magnetômetro
constexpr uint8_t HMC5883L_ADDRESS = 0x1E;
constexpr uint8_t HMC5883L_ID_REGISTER = 0x0A;
constexpr uint8_t HMC5883L_STATUS_REGISTER = 0x09;
constexpr uint8_t HMC5883L_CONFIG_A_REGISTER = 0x00;
constexpr uint8_t HMC5883L_ID_A = 'H';
constexpr uint8_t HMC5883L_ID_B = '4';
constexpr uint8_t HMC5883L_ID_C = '3';

bool hmc5883lPresente()
{
    Wire.beginTransmission(HMC5883L_ADDRESS);
    Wire.write(HMC5883L_ID_REGISTER); //começo i2c
    if (Wire.endTransmission(false) != 0)
        return false;

    if (Wire.requestFrom(HMC5883L_ADDRESS, 3,
                         static_cast<uint8_t>(true)) != 3 || Wire.available() < 3)
        return false; //pedir 3 bytes do endereço

    //ler os registradores que definimos para permitir inicialização
    const int idA = Wire.read();
    const int idB = Wire.read();
    const int idC = Wire.read();
    return idA == HMC5883L_ID_A && idB == HMC5883L_ID_B && idC == HMC5883L_ID_C;
}

//função para escrever em um registrador i2c
bool hmc5883lEscreverRegistro(uint8_t registro, uint8_t valor)
{
    Wire.beginTransmission(HMC5883L_ADDRESS);
    Wire.write(registro);
    Wire.write(valor);
    return Wire.endTransmission() == 0;
}

//checa a leitura do registrador que devolve o status do magnetômetro
bool hmc5883lAmostraPronta() //se retornar válores válidos permite funcionamento
{
    Wire.beginTransmission(HMC5883L_ADDRESS);
    Wire.write(HMC5883L_STATUS_REGISTER);
    if (Wire.endTransmission(false) != 0 ||
        Wire.requestFrom(HMC5883L_ADDRESS, 1,
                         static_cast<uint8_t>(true)) != 1 || Wire.available() < 1)
        return false;

    const int status = Wire.read();
    return status >= 0 && (status & 0x03) != 0;
}
} //final do namespace

struct DadosCalibracao
{
    uint32_t identificador;
    uint16_t versao;
    float offset_x;
    float offset_y;
    float offset_z;
    float escala_x;
    float escala_y;
    float escala_z;
    uint32_t validacaoSomatorio; //aplicação no código da EEPROMM
};

//algorítmo para validar um conjunto de dados, se são válidos, 
//documentação: https://en.wikipedia.org/wiki/Fowler%E2%80%93Noll%E2%80%93Vo_hash_function
uint32_t Algoritmo_validacaoEEPROMM(const uint8_t *dados, size_t tamanho)
{
    uint32_t hash = 2166136261UL; //hash é uma simplificação de vários dados em uma váriavel única formada pela combinação de XOR de cada dado
    for (size_t i = 0; i < tamanho; ++i)
    {
        hash ^= dados[i]; //aplicação da XOR em cada dado do array
        hash *= 16777619UL; //constante da documentação
    }
    return hash;
}

MAG_SENSOR::MAG_SENSOR() : mag(1) {} //qualquer valor funciona, é um construtor que a biblioteca "Adafruit_HMC5883_U" requer, permite o uso de vários magnetometros com números diferentes

bool MAG_SENSOR::mag_init() //iinicialização magnetômetro
{
    sensor_pronto = mag.begin() && hmc5883lPresente();
    if (!sensor_pronto)
    {
        calibracao_valida = false; 
        calibracao_status = SENSOR_AUSENTE;
        return false;
    }
    //seta parâmetros
    mag.setMagGain(HMC5883_MAGGAIN_1_3); //ganho ideal, é passível de ajuste, mas este é o recomendado para leitura em relação ao eixo terrestre
   
    if (!hmc5883lEscreverRegistro(HMC5883L_CONFIG_A_REGISTER, 0x18)) // 75 Hz
    {
        sensor_pronto = false;
        calibracao_valida = false;
        calibracao_status = SENSOR_AUSENTE;
        return false;
    }

    if (!storage_pronto)
        storage_pronto = EEPROM.begin(128); //esp32 normalmente não possui EEPROMM, mas a biblioteca oferece uma alternativa salvando os dados na flash memory 
    calibracao_valida = storage_pronto && carregarCalibracao();
    calibracao_status = calibracao_valida ? CALIBRADO : NAO_CALIBRADO; //retorna o estado da calibração do mag
    return true;
}

bool MAG_SENSOR::mag_ler()
{   
    //checagem inicial da amostra 
    if (!sensor_pronto || !hmc5883lAmostraPronta())
        return false;

    sensors_event_t evento; //parâmetro para obter taxa de evento (leituras EIXOS) do magnetometro
    if (!mag.getEvent(&evento) || !isfinite(evento.magnetic.x) || !isfinite(evento.magnetic.y) || !isfinite(evento.magnetic.z))
        return false; //nenhum dos eixos retornou valores válidos

    //leitira dados mag
    float x_dadoBruto = evento.magnetic.x;
    float y_dadoBruto = evento.magnetic.y;
    float z_dadoBruto = evento.magnetic.z;
    float intensidade = sqrtf(x_dadoBruto * x_dadoBruto + y_dadoBruto * y_dadoBruto + z_dadoBruto * z_dadoBruto); //pitágoras 3 dimensões
    if (!isfinite(intensidade) || intensidade < 5.0f || intensidade > 1000.0f)
        return false; //joga no lixo valores muito altos

    if (getCalibrando()) //por causa do enum é, comparamos estados que queremos, 0 é não calibrado.
        coletarCalibracao(x_dadoBruto, y_dadoBruto, z_dadoBruto);

    mag_mx = (x_dadoBruto - offset_x) * escala_x;
    mag_my = (y_dadoBruto - offset_y) * escala_y;
    mag_mz = (z_dadoBruto - offset_z) * escala_z;

    //correção a partir do offset dos eixos
    float intensidade_corrigida = sqrtf(mag_mx * mag_mx + mag_my * mag_my + mag_mz * mag_mz); //valor a partir dos offsets
    if (getCalibrado() && !getCalibrando() &&
        (!isfinite(intensidade_corrigida) || intensidade_corrigida < 10.0f || intensidade_corrigida > 150.0f))
        return false; //valida dados

    if (getCalibrando() && millis() - inicio_calibracao >= TEMPO_CALIBRACAO_MS)
        finalizarCalibracao(); 

    return true;
}

bool MAG_SENSOR::iniciarCalibracao()
{
    if (!sensor_pronto)
        return false;
    if (getCalibrando())
        return true;

    min_x = min_y = min_z = INFINITY; //determina os limites a serem calculados 
    max_x = max_y = max_z = -INFINITY;
    amostras_calibracao = 0; //n° de amostras para calibração
    inicio_calibracao = millis(); //salvar tempo ciclo de calibração
    calibracao_status = CALIBRANDO;
    return true;
}

void MAG_SENSOR::rejeitarCalibracao() { calibracao_status = sensor_pronto ? CALIBRACAO_FALHOU : SENSOR_AUSENTE; }

float MAG_SENSOR::getProgresso() const //função para mapear o tempo em porcentagem, relaciona-se com o tempo de calibração
{
    if (calibracao_status == CALIBRADO)
        return 100.0f;
    if (calibracao_status != CALIBRANDO)
        return 0.0f;

    float progresso = (millis() - inicio_calibracao) * 100.0f / TEMPO_CALIBRACAO_MS;
    return progresso > 100.0f ? 100.0f : progresso;
}

void MAG_SENSOR::coletarCalibracao(float x, float y, float z)
{
    //corrige valores a partir das leituras
    if (x < min_x) min_x = x;
    if (x > max_x) max_x = x;
    if (y < min_y) min_y = y;
    if (y > max_y) max_y = y;
    if (z < min_z) min_z = z;
    if (z > max_z) max_z = z;
    if (amostras_calibracao < UINT16_MAX) //n° máximos de amostras
        amostras_calibracao++; 
}

bool MAG_SENSOR::finalizarCalibracao()
{
    //enquanto o magnetômetro é movimentado ele traça "circulos" em cada eixo 
    const float raio_x = (max_x - min_x) * 0.5f;
    const float raio_y = (max_y - min_y) * 0.5f;
    const float raio_z = (max_z - min_z) * 0.5f;

    if (amostras_calibracao < 300 ||
        !isfinite(raio_x) || !isfinite(raio_y) || !isfinite(raio_z) ||
        raio_x < 6.0f || raio_y < 6.0f || raio_z < 6.0f ||
        raio_x > 500.0f || raio_y > 500.0f || raio_z > 500.0f)
    {
        calibracao_status = CALIBRACAO_FALHOU; //valores inválidos na
        return false;
    }

    //cálculo das novas escalas a partir de um valor médio de cada eixo
    const float raio_medio = (raio_x + raio_y + raio_z) / 3.0f;
    const float nova_escala_x = raio_medio / raio_x;
    const float nova_escala_y = raio_medio / raio_y;
    const float nova_escala_z = raio_medio / raio_z;
    
    if (!isfinite(nova_escala_x) || !isfinite(nova_escala_y) ||
        !isfinite(nova_escala_z) ||
        nova_escala_x < 0.2f || nova_escala_x > 5.0f ||
        nova_escala_y < 0.2f || nova_escala_y > 5.0f ||
        nova_escala_z < 0.2f || nova_escala_z > 5.0f)
    {
        calibracao_status = CALIBRACAO_FALHOU; //nova_escala em qualquer um dos eixos retornou valores inválidos
        return false;
    }

    //definição dos offsets
    const float offsetAnteriorX = offset_x;
    const float offsetAnteriorY = offset_y;
    const float offsetAnteriorZ = offset_z;
    const float escalaAnteriorX = escala_x;
    const float escalaAnteriorY = escala_y;
    const float escalaAnteriorZ = escala_z;

    //produção dos offsets (ou divergências do valor ideal) e a escala que foi produzida
    offset_x = (max_x + min_x) * 0.5f;
    offset_y = (max_y + min_y) * 0.5f;
    offset_z = (max_z + min_z) * 0.5f;
    escala_x = nova_escala_x;
    escala_y = nova_escala_y;
    escala_z = nova_escala_z;
    if (!salvarCalibracao()) //falha na calibração salva
    {
        offset_x = offsetAnteriorX;
        offset_y = offsetAnteriorY;
        offset_z = offsetAnteriorZ;
        escala_x = escalaAnteriorX;
        escala_y = escalaAnteriorY;
        escala_z = escalaAnteriorZ;
        calibracao_status = CALIBRACAO_FALHOU;
        return false; 
    }
    //ao passar por todas as checagens retorna uma confirmação
    calibracao_valida = true;
    calibracao_status = CALIBRADO;
    return true;
}

bool MAG_SENSOR::salvarCalibracao()
{
    if (!storage_pronto || EEPROM.length() < sizeof(DadosCalibracao))
        return false;//checa se dado cabe na EEPROMM e a inicialização da EEPROMM ocorreu

    //chamado da struct dados
    DadosCalibracao dados = {};
    dados.identificador = IDENTIFICADOR; 
    dados.offset_x = offset_x;
    dados.offset_y = offset_y;
    dados.offset_z = offset_z;
    dados.escala_x = escala_x;
    dados.escala_y = escala_y;
    dados.escala_z = escala_z;
    
    
    uint8_t buffer[sizeof(DadosCalibracao)]; //cria um buffer que acomoda os dados da calibração
    memcpy(buffer, &dados, sizeof(dados)); //copia em um buffer os dados 
    dados.validacaoSomatorio = Algoritmo_validacaoEEPROMM(
        buffer + sizeof(dados.identificador),
        offsetof(DadosCalibracao, validacaoSomatorio) - sizeof(dados.identificador));
        //valida os dados da calibração, através do algoritmo de validação proposto
   
    EEPROM.put(0, dados); //copia dados a partir do endereço 0
    if (!EEPROM.commit())
        return false;

    DadosCalibracao verificado = {};
    EEPROM.get(0, verificado); //verifica o primeiro byte 
    const uint32_t checksumVerificado = Algoritmo_validacaoEEPROMM(
        reinterpret_cast<const uint8_t*>(&verificado) + sizeof(verificado.identificador),
        offsetof(DadosCalibracao, validacaoSomatorio) - sizeof(verificado.identificador));
    //reinterpret_cast é necessário pois converte o endereço, para um ponteiro para que o algoritmo possa funcionar
   
    return verificado.identificador == dados.identificador &&
           verificado.versao == dados.versao &&
           verificado.validacaoSomatorio == dados.validacaoSomatorio &&
           checksumVerificado == dados.validacaoSomatorio &&
           verificado.offset_x == dados.offset_x &&
           verificado.offset_y == dados.offset_y &&
           verificado.offset_z == dados.offset_z &&
           verificado.escala_x == dados.escala_x &&
           verificado.escala_y == dados.escala_y &&
           verificado.escala_z == dados.escala_z;
} //retorna os novos valores da struct

bool MAG_SENSOR::carregarCalibracao()
{
    if (!storage_pronto || EEPROM.length() < sizeof(DadosCalibracao))
        return false; //checa dados válidos

    DadosCalibracao dados = {};
    EEPROM.get(0, dados); //carrega os dados salvos na mémoria flash do esp32
    const uint32_t checksum = Algoritmo_validacaoEEPROMM(
        reinterpret_cast<const uint8_t*>(&dados) + sizeof(dados.identificador),
        offsetof(DadosCalibracao, validacaoSomatorio) - sizeof(dados.identificador));
        //checa validade dos dados dentro da EEPROMM através do algorítmo FNV-1a

        //se for inválido retorna falso
        if (dados.identificador != IDENTIFICADOR || dados.versao != CALIBRACAO_VERSAO ||
        dados.validacaoSomatorio != checksum ||
        !isfinite(dados.offset_x) || !isfinite(dados.offset_y) ||
        !isfinite(dados.offset_z) || !isfinite(dados.escala_x) ||
        !isfinite(dados.escala_y) || !isfinite(dados.escala_z) ||
        dados.escala_x < 0.2f || dados.escala_x > 5.0f ||
        dados.escala_y < 0.2f || dados.escala_y > 5.0f ||
        dados.escala_z < 0.2f || dados.escala_z > 5.0f)
        return false;

    //caso dados válidos, carrega os offsets também
    offset_x = dados.offset_x;
    offset_y = dados.offset_y;
    offset_z = dados.offset_z;
    escala_x = dados.escala_x;
    escala_y = dados.escala_y;
    escala_z = dados.escala_z;
    return true;
}
