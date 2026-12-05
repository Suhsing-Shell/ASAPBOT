# ASAPBOT

Projeto de robô móvel diferencial destinado a percorrer uma pista fechada. O
repositório reúne protótipos de simulação em Python, firmware para ESP32-S3 com
ESP-IDF e documentação de referência do hardware.

> **Segurança — partida automática:** o firmware está configurado com
> `ROBOT_MOTOR_ENABLE=1` em `firmware_espidf/main/robot_config.h`. Após a
> gravação e a alimentação do robô, os motores podem ser acionados
> automaticamente quando as verificações de inicialização forem concluídas.
> A compilação não valida a montagem elétrica ou mecânica. Teste o corte físico
> do driver e supervisione a primeira partida.

## Estrutura do repositório

- `teste1.py`–`teste4.py`: protótipos independentes de simulação em Python.
  `teste3.py` é a versão mais recente; os demais scripts registram versões e
  experimentos anteriores. Eles não são dependências do firmware.
- `requirements.txt`: dependências da simulação (`numpy` e `matplotlib`).
- `firmware_espidf/`: projeto ESP-IDF para ESP32-S3. A configuração atual
  contempla TB6612FNG, dois motores DC, encoders das rodas, BMI160, dois
  VL53L0X e uma cabeça móvel com servo SG5010 e encoder incremental.
- `datasheety/Pinos ESP32.txt`: referência de pinagem utilizada na configuração
  do firmware.
- `firmware_espidf/README.md`: pinagem, pressupostos de navegação, sequência de
  inicialização, limitações e instruções específicas do firmware.
- `LICENSE`: licença aplicável ao código do projeto; não concede direitos
  adicionais sobre documentos ou outros materiais de terceiros.

Os PDFs de fabricantes armazenados localmente em `datasheety/` são excluídos
pelo `.gitignore`. Antes de redistribuir qualquer material de terceiros,
verifique os termos aplicáveis e obtenha as permissões necessárias. O README do
firmware inclui referências aos fabricantes. Arquivos gerados e configurações
locais — incluindo diretórios `build/`, `.venv/`, `managed_components/`,
`sdkconfig` e o binário compilado — também não são versionados; são gerados ou
recriados no ambiente de destino.

## Simulação em Python

Requisitos: Python instalado e PowerShell aberto na raiz do repositório.

```powershell
py -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
python teste3.py
```

Se a política de execução do PowerShell impedir a ativação do ambiente virtual,
execute os comandos diretamente pelo interpretador do ambiente:

```powershell
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe teste3.py
```

## Firmware ESP32-S3

Instale e configure o ESP-IDF 6.x e as ferramentas Espressif para Windows/VS
Code. No VS Code, abra `firmware_espidf` como projeto ESP-IDF e selecione o alvo
`esp32s3`. No terminal do ESP-IDF, a partir da raiz do repositório:

```powershell
cd .\firmware_espidf
idf.py set-target esp32s3
idf.py build
```

O binário de aplicação é gerado em
`firmware_espidf/build/asapbot_firmware.bin`. A compilação não grava a placa.
Com a placa conectada por USB de dados, substitua `COMx` pela porta serial
correta:

```powershell
idf.py -p COMx flash
idf.py -p COMx monitor
```

Também é possível gravar e iniciar o monitor serial em sequência com
`idf.py -p COMx flash monitor`. Consulte
[firmware_espidf/README.md](firmware_espidf/README.md) antes de energizar os
motores. Verifique a pinagem, as fontes, o GND comum, os sinais dos encoders e o
corte físico do TB6612FNG. A cabeça deve estar centralizada manualmente antes
da inicialização. A estratégia e os sensores precisam ser validados na
montagem física; uma compilação bem-sucedida não comprova o funcionamento do
robô na pista.

## Clonar e publicar alterações

Para obter o código-fonte em outro computador:

```powershell
git clone https://github.com/Suhsing-Shell/ASAPBOT.git
cd ASAPBOT
```

Antes de publicar alterações, revise os arquivos modificados e os que serão
incluídos no commit:

```powershell
git status --short
git diff --check
```

O `.gitignore` exclui builds, configurações locais e PDFs de referência; ele
não substitui a revisão de arquivos pessoais ou credenciais. Após revisar o
conteúdo staged, o fluxo usual é:

```powershell
git add .
git diff --cached --check
git status --short
git commit -m "Descreva as alterações"
git push -u origin HEAD
```

O parâmetro `-u` configura o upstream na primeira publicação do branch. Nas
publicações seguintes, normalmente basta executar `git push`.
