# ASAPBOT

Projeto do robô diferencial de pista fechada: simulação em Python e firmware
para ESP32-S3 com ESP-IDF.

## Conteúdo

- `teste3.py`: simulação principal do robô, controle, EKF, sensores ToF e
  visualizações.
- `teste1.py`, `teste2.py`, `teste4.py`: versões/protótipos anteriores da
  simulação.
- `firmware_espidf/`: projeto ESP-IDF para BMI160, dois VL53L0X, TB6612FNG,
  encoders das rodas e scanner 28BYJ-48/ULN2003. Veja o
  [guia do firmware](firmware_espidf/README.md).
- `datasheety/`: PDFs de referência locais; não são incluídos no Git.

## Executar a simulação

Requer Python e os pacotes listados em `requirements.txt`. No PowerShell:

```powershell
py -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
python teste3.py
```

## Compilar o firmware

Instale ESP-IDF 6.0 ou mais recente e siga as instruções em
[`firmware_espidf/README.md`](firmware_espidf/README.md). A compilação não
grava a placa e os motores das rodas ficam desabilitados por padrão.

## Hardware e segurança

O mapa de GPIO, geometria, contagem/redução dos encoders, orientação dos ToF,
bias da IMU e ganhos do controle ainda precisam ser conferidos e calibrados
para a montagem física. Consulte `firmware_espidf/main/robot_config.h`.
Não habilite os motores sem testar a fiação, o botão de emergência e o controle
com as rodas suspensas.

## Documentação dos componentes

Os datasheets devem ser obtidos diretamente de seus fabricantes:

- [ESP32-S3 — Espressif](https://www.espressif.com/en/products/socs/esp32-s3)
- [BMI160 — Bosch Sensortec](https://www.bosch-sensortec.com/products/motion-sensors/imus/bmi160/)
- [VL53L0X — STMicroelectronics](https://www.st.com/en/imaging-and-photonics-solutions/vl53l0x.html)
- [TB6612FNG — Toshiba](https://toshiba.semicon-storage.com/ap-en/semiconductor/product/motor-driver-ics/brushed-dc-motor-driver-ics/detail.TB6612FNG.html)

Os arquivos em `datasheety/` são ignorados para evitar redistribuir PDFs de
terceiros. O documento `LULATRON_2000.pdf` também pode ser mantido localmente
ou compartilhado separadamente conforme a licença/autoria aplicável.
