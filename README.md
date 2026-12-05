# ASAPBOT

Projeto de robô diferencial para percorrer uma pista fechada. Este repositório
reúne protótipos de simulação em Python, firmware para ESP32-S3/ESP-IDF e
documentação de montagem.

> **Atenção: o firmware atual pode iniciar os motores automaticamente.**
> `ROBOT_MOTOR_ENABLE=1` em `firmware_espidf/main/robot_config.h`. Depois de
> gravar e alimentar o robô, ele pode começar a se mover após as verificações
> de inicialização. Faça o primeiro teste supervisionado, mantenha o corte
> físico acessível e não confie na compilação como validação do hardware.

## Conteúdo do repositório

- `teste1.py` a `teste4.py`: protótipos de simulação em Python. `teste3.py` é
  a simulação mais recente; os outros arquivos são versões/experimentos
  anteriores, não módulos necessários para compilar o firmware.
- `requirements.txt`: dependências Python da simulação (`numpy` e `matplotlib`).
- `firmware_espidf/`: firmware e projeto ESP-IDF para ESP32-S3. O hardware
  configurado inclui TB6612FNG, dois motores DC, encoders das rodas, BMI160,
  dois VL53L0X e cabeça móvel com servo SG5010 e encoder incremental.
- `datasheety/Pinos ESP32.txt`: referência local da pinagem usada no firmware.
- `firmware_espidf/README.md`: pinagem, inicialização, estratégia de navegação,
  limitações e instruções detalhadas de compilação/gravação.
- `LICENSE`: licença do código deste repositório. Ela não concede direitos
  sobre datasheets ou outros materiais de terceiros.

Os PDFs de fabricantes guardados localmente em `datasheety/` são ignorados pelo
Git. Não os publique nem redistribua sem verificar a licença e obter autorização
quando necessária. O README do firmware contém links para os fabricantes.
Arquivos gerados, como `build/`, `.venv/`, `managed_components/` e configurações
locais do ESP-IDF, também são ignorados; eles são recriados no computador de
destino. Portanto, o binário `.bin` compilado não é enviado junto com o código:
gere-o novamente na máquina de destino seguindo as instruções abaixo.

## Executar a simulação no Windows

Instale Python e, no PowerShell aberto na pasta `ASAPBOT`, execute:

```powershell
py -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
python teste3.py
```

Se a política do PowerShell impedir a ativação do ambiente virtual, use
`.venv\Scripts\python.exe -m pip install -r requirements.txt` e depois
`.venv\Scripts\python.exe teste3.py`.

## Preparar, compilar e gravar o firmware

1. Instale o **ESP-IDF 6.x** e as ferramentas Espressif para Windows/VS Code.
   O projeto seleciona o alvo ESP32-S3 e usa o ESP-IDF Component Manager para
   obter as dependências descritas em `firmware_espidf/main/idf_component.yml`.
2. No VS Code, abra `firmware_espidf` como pasta do projeto ESP-IDF e selecione
   o alvo `esp32s3`. No terminal ESP-IDF, a sequência equivalente é:

   ```powershell
   cd .\firmware_espidf
   idf.py set-target esp32s3
   idf.py build
   ```

3. O binário de aplicação será gerado em
   `firmware_espidf/build/asapbot_firmware.bin`. A compilação **não** grava a
   placa.
4. Com a placa conectada por USB de dados, identifique a porta COM correta e
   grave com:

   ```powershell
   idf.py -p COMx flash
   ```

   Substitua `COMx` pela porta real (por exemplo, `COM5`). Para acompanhar os
   logs após a gravação, use `idf.py -p COMx monitor` ou
   `idf.py -p COMx flash monitor`.

5. Antes de alimentar os motores, confira a pinagem real, as fontes, o GND
   comum, o sentido dos encoders/motores e o corte físico do TB6612. A cabeça
   com encoder incremental precisa estar centralizada manualmente antes de
   ligar. Mantenha o robô suspenso ou use uma área segura no primeiro teste.

Veja [firmware_espidf/README.md](firmware_espidf/README.md) antes de gravar:
ele documenta os pressupostos da pista, a rota principal e a rota reserva.
Mesmo com compilação bem-sucedida, o percurso, a calibração mecânica e os
sensores precisam ser validados na montagem física.

## Obter o projeto em outro computador

Clone o repositório pelo GitHub, em vez de copiar a pasta de build:

```powershell
git clone https://github.com/Suhsing-Shell/ASAPBOT.git
cd ASAPBOT
```

Depois siga a seção de simulação ou de firmware acima. Confira o que será
enviado antes de publicar alterações:

```powershell
git status --short
git diff --check
```

O `.gitignore` exclui arquivos gerados, configurações locais e PDFs de
referência. Revise também se não há credenciais ou arquivos pessoais antes de
adicionar e enviar alterações ao GitHub.

Para publicar alterações no branch atual, depois de revisar a lista acima:

```powershell
git add .
git diff --cached --check
git status --short
git commit -m "Descreva as alterações"
git push -u origin HEAD
```

O último comando configura o upstream na primeira publicação do branch; depois
disso, `git push` normalmente é suficiente. Revise os arquivos staged antes de
commitar: `.gitignore` evita arquivos conhecidos, mas não substitui essa revisão.
