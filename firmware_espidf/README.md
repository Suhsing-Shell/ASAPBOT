# Firmware ASAPBOT — ESP32-S3 / ESP-IDF

Firmware experimental de navegação diferencial para dois motores RK
370CA-15370 acionados por TB6612FNG, com encoders incrementais nas rodas,
BMI160, dois sensores VL53L0X e cabeça móvel com servo SG5010 e encoder
incremental. As tarefas de controle e sensores são distribuídas entre os dois
núcleos do ESP32-S3.

> **Segurança — acionamento automático:** `ROBOT_MOTOR_ENABLE=1` em
> `main/robot_config.h`. Após as verificações de inicialização e a varredura da
> cabeça, o firmware pode acionar as rodas sem comando externo. A velocidade
> máxima configurada é `0,08 m/s`; em modo degradado, `0,03 m/s`. A compilação
> não valida a instalação elétrica, os sentidos dos motores, a resposta dos
> sensores nem a capacidade de completar o percurso. Supervisione os testes e
> mantenha acessível o corte físico do driver.

## Requisitos, compilação e gravação

- ESP-IDF 6.x configurado para Windows e alvo ESP32-S3.
- O ESP-IDF Component Manager obtém as dependências listadas em
  `main/idf_component.yml`; as versões resolvidas estão registradas em
  `dependencies.lock`.
- No terminal ESP-IDF, a partir desta pasta, configure o alvo e compile:

  ```powershell
  idf.py set-target esp32s3
  idf.py build
  ```

- O binário de aplicação será gerado em `build/asapbot_firmware.bin`.
  A compilação não grava a placa.
- Para gravar, substitua `COMx` pela porta serial correta:

  ```powershell
  idf.py -p COMx flash
  ```

- Para acompanhar a telemetria após a gravação:

  ```powershell
  idf.py -p COMx monitor
  ```

  Também é possível executar `idf.py -p COMx flash monitor`.

## Pinagem configurada

A tabela reflete a pinagem descrita em `../datasheety/Pinos ESP32.txt`.
Confirme-a na montagem física antes de alimentar o sistema.

| Componente | Sinais | GPIO ESP32-S3 |
| --- | --- | --- |
| TB6612FNG — motor esquerdo | PWMA / AIN1 / AIN2 | 1 / 2 / 42 |
| TB6612FNG — motor direito | PWMB / BIN1 / BIN2 | 48 / 47 / 21 |
| Encoder da roda esquerda | A / B | 4 / 5 |
| Encoder da roda direita | A / B | 6 / 7 |
| BMI160 | SDA / SCL | 10 / 9 |
| VL53L0X frontal | SDA / SCL | 10 / 9 |
| VL53L0X traseiro | SDA / SCL | 13 / 12 |
| Servo SG5010 | Sinal PWM | 15 |
| Encoder da cabeça | A / B | 40 / 39 |

O BMI160 e o VL53L0X frontal compartilham o barramento I2C em GPIO 9/10. O
VL53L0X traseiro usa GPIO 12/13 em um segundo barramento, permitindo que os dois
sensores mantenham o endereço padrão `0x29`. Os pinos GPIO1 dos ToF e os pinos
de interrupção do BMI160 não são usados pelo firmware.

O pino `STBY` do TB6612FNG depende do corte físico externo informado para a
montagem e não é controlado pelo ESP32. `ROBOT_ESTOP_ENABLE=0`, pois não há uma
entrada de parada de emergência indicada na pinagem. O corte externo deve
desabilitar o driver pela entrada `STBY` ou interromper sua alimentação; teste-o
antes de qualquer ensaio com as rodas no chão.

## Inicialização e supervisão

1. As saídas PWM das rodas iniciam em zero e os contadores dos encoders são
   inicializados.
2. O servo recebe o comando central. Como o encoder da cabeça é incremental e
   não fornece posição absoluta após desligamento, centralize a cabeça
   manualmente antes de ligar.
3. O firmware inicializa a IMU e os ToF e tenta obter cinco leituras válidas de
   cada sensor. Leituras inválidas são descartadas. Sem leitura frontal válida,
   a tração permanece bloqueada; a falha do ToF traseiro limita a velocidade a
   `0,03 m/s`.
4. Com o robô parado e nivelado, estima os vieses X/Y/Z do giroscópio durante
   aproximadamente três segundos. Se houver movimento ou dispersão excessiva,
   repete a coleta até três vezes; se não estabilizar, aborta a inicialização.
   O bias Z é usado na estimativa de yaw.
5. A pose inicial do mapa é `(x, y, theta) = (0, 0, pi/2)`: norte corresponde
   ao eixo `+Y`. A frente do robô precisa estar alinhada à direção norte
   adotada para o mapa da pista. Essa referência é relativa; o BMI160 não
   fornece orientação absoluta para o norte geográfico.
6. A cabeça executa uma varredura inicial de ±45°. Se o encoder não confirmar
   as posições comandadas, a tração permanece bloqueada. Durante a navegação,
   a cabeça oscila ±20° e pode fazer varreduras até ±80°.
7. O controle principal usa as leituras ToF para centralizar o robô entre
   paredes, limitar a velocidade e tratar curvas. O EKF combina odometria,
   giroscópio e correções ToF. A telemetria registra o estado, a pose e as
   leituras disponíveis.
8. Inclinação persistente, impacto detectado pelo acelerômetro, rotação
   inesperada, erro nas saídas dos motores e falhas persistentes de encoders
   levam à parada das rodas. Falha de acompanhamento do encoder da cabeça
   interrompe a varredura e bloqueia a tração.

O teste automático de movimento dos encoders das rodas no boot foi omitido para
evitar deslocamento inesperado. A supervisão dos pulsos ocorre durante o
movimento comandado.

## Navegação e rota reserva

### Controle principal

O controle principal estima a posição relativa às paredes e procura manter o
robô centralizado no corredor. Quando uma leitura frontal indica uma curva a
até `0,30 m`, o robô para e mede os setores laterais com três amostras por
setor. Seleciona o lado com maior distância livre que ultrapasse a abertura
mínima configurada, executa uma rotação de 90° controlada pelo yaw da IMU e
retoma o avanço após reencontrar as duas paredes. Se não houver saída com folga
suficiente ou o corredor não puder ser reencontrado, tenta a rota reserva
descrita abaixo quando os sensores necessários estiverem válidos e a pose
estimada for compatível com o trajeto; caso contrário, permanece parado.

### Rota reserva baseada nas medições

Se o seguimento de paredes permanecer inválido ou exceder os limites de erro
por `1,5 s`, o firmware pode passar para uma rota predefinida. Essa rota usa
odometria dos encoders e yaw da IMU, com velocidade máxima de `0,03 m/s`.
Também depende de ToF frontal válido. Falhas de IMU, encoders ou saídas de
motor continuam sendo condições de parada: a rota reserva não substitui esses
componentes.

O caminho central foi descrito a partir do início, com a frente apontada para
norte. As distâncias abaixo estão em centímetros:

`176,5; 57; 175; 57,5; 57,5; 59; 57,5; 89; 87; 57; 116; 118; 57,5; 118; 57; 118.`

Após cada segmento, exceto o último, os giros configurados são:

`esquerda; esquerda; direita; direita; direita; esquerda; esquerda; esquerda;`
`direita; direita; direita; esquerda; esquerda; direita; direita.`

O mapa parte de `(0,0)` com norte em `+Y`; portanto, a orientação física no
início precisa corresponder a essa referência. A medida `29,5 cm` foi descrita
como a distância da parede até a entrada da abertura, mas não consta entre os
16 segmentos codificados. Se ela representar um deslocamento que o centro do
robô deve percorrer, a rota precisa ser atualizada. A rota reserva para as
rodas na extremidade do último segmento programado; o controle principal não
reconhece visualmente o quadriculado de chegada e requer parada manual.

## Parâmetros e limitações conhecidos

- Diâmetro nominal das rodas: `60 mm`; distância entre centros: `110 mm`.
- Dimensões informadas do chassi: `130 × 110 mm`.
- Encoders das rodas: `32` linhas por volta do eixo do motor, decodificação em
  quadratura x4 e redução mecânica de `23:1` (23 voltas do motor por volta da
  roda). Conversão nominal: `2.944` contagens por volta da roda. A velocidade é
  estimada pelo intervalo entre pulsos; a resolução depende da montagem e do
  sinal real dos encoders.
- Encoder da cabeça: `898` linhas por volta do eixo de saída do servo,
  quadratura x4; sinais informados como `3,3 V`.
- Endereço configurado do BMI160: `0x69`. Confirme o nível do pino SDO na placa
  usada; se estiver ligado ao GND, o endereço deve ser alterado em
  `main/robot_config.h`.
- O servo SG5010 tem curso indicado de 180° e alimentação especificada entre
  4,8 e 6,6 V. O firmware usa PWM de 50 Hz, pulso central de 1500 µs e faixa
  inicial de 1000–2000 µs; esses valores devem ser verificados com o servo e a
  montagem reais. O movimento está limitado por software a ±80°.
- Os sinais dos encoders foram informados como 3,3 V. Confirme o GND comum e
  não aplique sinais de 5 V diretamente aos GPIOs do ESP32-S3.

Os parâmetros de zona morta, `K_ESC` e PID são valores iniciais. Datasheets não
determinam a relação entre PWM e velocidade sob a carga, a bateria e o atrito
reais. A redução mecânica e os dados dos encoders também devem ser confirmados
na montagem. Sem essa validação, a distância estimada por odometria pode se
desviar do trajeto real.

Não há medição de tensão da bateria nem sinal de diagnóstico do TB6612FNG
conectados ao ESP32; essas condições não podem ser verificadas pelo firmware.
O detector de impacto usa a variação do módulo da aceleração em relação à
gravidade e constitui uma heurística, não uma proteção certificada. O firmware
é experimental e não garante a conclusão do percurso nem a prevenção de
colisões.

## Verificações antes da primeira partida

1. Compare a pinagem documentada com a montagem e confira as tensões dos sinais.
2. Use fontes adequadas para os motores e o servo, com GND comum; não alimente
   essas cargas pelos GPIOs ou pelo regulador da placa.
3. Teste o corte físico do `STBY` antes de colocar o robô no chão.
4. Centralize manualmente a cabeça e mantenha o robô parado e nivelado durante
   a estimativa inicial do bias da IMU.
5. Faça o primeiro teste em área controlada, com supervisão direta e o corte
   físico acessível. O firmware pode iniciar a tração automaticamente.
