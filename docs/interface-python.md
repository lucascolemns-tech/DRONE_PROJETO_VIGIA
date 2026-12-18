# Desenvolvimento da interface Python

O projeto usa Python 3 e Tkinter/Tk compatível. Não há versão mínima declarada. As dependências externas importadas diretamente estão em `requirements.txt`: `customtkinter`, `matplotlib`, `numpy`, `opencv-python` e `Pillow`.

No Windows, a partir da raiz:

```powershell
cd INTERFACE_PYTHON
py -m venv .venv
.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
python main.py
```

Este procedimento foi derivado da estrutura e dos imports; não foi executado nem validado neste ambiente.

## Configuração atual

`config.py` lê `META_DRONE_ESP_HOST`, depois `META_DRONE_ESP_IP`, e usa `172.21.118.132` como default neste ZIP. TCP usa porta `1244`; vídeo usa `http://<host>:81/stream`. O cliente de controle é `ferramentas/controle_precision.exe`. Os limites de eixos, defaults de PID e timeout também estão no arquivo; não altere sem revisar impactos no firmware.

`controle_hardware.py` inicia o executável e espera linhas com quatro números separados por vírgula. O repositório inclui `ferramentas/controle.cpp`, mas não documenta uma compilação reproduzível em diferentes toolchains; por isso o `.exe` requerido foi mantido.

O código cria `logs/` e grava dados para gráficos. O CSV já versionado foi preservado como possível dado histórico. Arquivos locais novos nessa pasta são ignorados.
