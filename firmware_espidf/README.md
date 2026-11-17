# Firmware ASAPBOT — ESP32-S3 / ESP-IDF

Firmware inicial de navegação diferencial para dois motores DC com TB6612FNG,
encoders em quadratura, BMI160 e dois VL53L0X em uma cabeça giratória pelo
28BYJ-48 com ULN2003. As tarefas usam os dois núcleos do ESP32-S3.

> **Não é firmware pronto para dirigir sem calibração.** A compilação valida o
> código, não os pinos, a montagem, os sinais dos encoders ou a estabilidade do
> controle no robô físico. Os motores das rodas começam desabilitados.

## Requisitos e compilação

- ESP-IDF 6.0 ou mais recente (o projeto foi compilado com ESP-IDF 6.1).
- A extensão Espressif ESP-IDF para VS Code ou o terminal ESP-IDF.
- Placa ESP32-S3; nenhum hardware precisa estar conectado para compilar.

No terminal ESP-IDF, a partir desta pasta:

```text
idf.py set-target esp32s3
idf.py build
```

O Component Manager baixa os componentes BMI160 e VL53L0X na primeira
configuração. O `.bin` gerado fica em `build/asapbot_firmware.bin`.
Para gravar, conecte a placa e use `idf.py -p COMx flash monitor`, substituindo
`COMx` pela porta correta. A gravação é uma ação separada da compilação.

## Funcionamento

1. A inicialização mantém `STBY` do TB6612 em nível baixo, configura os
   encoders e inicializa o BMI160 e os dois ToF. O ToF dianteiro recebe o
   endereço `0x30`; o traseiro permanece em `0x29`. Cada sensor precisa de
   uma linha XSHUT independente.
2. O scanner do 28BYJ-48 percorre a faixa angular configurada e volta no
   sentido contrário. As leituras dos dois ToF são associadas ao ângulo da
   cabeça e projetadas para obter distâncias laterais e frontais.
3. A tarefa da IMU lê gyro e acelerômetro a 100 Hz. O gyro compensa as curvas;
   uma aceleração acima do limiar trava os motores das rodas até reiniciar.
4. As interrupções dos canais A/B dos encoders contam as transições em
   quadratura. A cada ciclo de controle, os pulsos estimam a velocidade das
   rodas e alimentam controladores PI independentes.
5. O controle a 50 Hz reduz a velocidade diante de obstáculos, para se as
   leituras estiverem ausentes/velhas ou muito próximas e corrige a direção
   pela diferença de distância às paredes.
6. A telemetria serial mostra ângulo do scanner, leituras da IMU e ToF e
   contadores dos encoders.

### Tarefas e núcleos

| Tarefa | Frequência | Núcleo |
| --- | ---: | ---: |
| IMU | 100 Hz | 1 |
| Controle das rodas | 50 Hz | 1 |
| Leitura/projeção dos ToF | 100 Hz | 0 |
| Scanner do motor de passo | passo a cada 3 ms | 0 |
| Telemetria | 5 Hz | 0 |

O mapa de tarefas é um ponto de partida. A utilização de dois núcleos, por si
só, não comprova desempenho em tempo real: medir atrasos, pilhas e atualização
dos sensores na placa antes de liberar o movimento.

## Valores de referência

Concentre os ajustes de montagem e calibração em
[`main/robot_config.h`](main/robot_config.h). Não é necessário alterar a lógica
para calibrar os valores abaixo.

| Grupo | Referências para ajustar |
| --- | --- |
| Placa/ligações | GPIOs de I2C, encoders, TB6612, ULN2003, XSHUT e botão de emergência |
| Rodas | diâmetro, distância entre rodas, linhas do encoder, relação do redutor e sinais A/B |
| Motores DC | velocidade máxima, limites PWM e ganhos/termo estático do PI |
| Seguidor de paredes | ganhos de centralização e gyro, limites de velocidade, distâncias e validade ToF |
| BMI160 | endereço I2C, sinais dos eixos, bias Z e limiar de impacto |
| Scanner | passos por volta, limite de varredura e ordem/sinais das bobinas |
| ToF | endereços, orientação dos sensores, faixa e temporização |

Os valores que vieram do simulador — por exemplo, roda de 43 mm e entre-eixos
de 80 mm — são apenas valores iniciais; confirme-os na montagem. “32 traços”
foi representado como 32 linhas por volta do eixo do encoder, decodificadas em
quadratura x4. Se os 32 traços se referirem à roda após a redução, deixe a
relação em 1; se o encoder estiver no eixo do motor antes da caixa de redução,
preencha a relação motor/roda medida. Confirme a contagem girando a roda uma
volta e comparando o contador serial.

As orientações dos sensores começam como 0° para o ToF dianteiro e 180° para o
traseiro, ambos presos à mesma cabeça. Se a montagem for diferente, ajuste
`TOF_FRONT_MOUNT_ANGLE_DEG` e `TOF_REAR_MOUNT_ANGLE_DEG`. A projeção supõe que o
eixo de rotação fica aproximadamente no centro do robô; offsets grandes exigem
medir a posição dos sensores e corrigir a geometria.

## Limitações de montagem que precisam ser resolvidas

- Os GPIOs são provisórios. Confirme cada pino no modelo exato da placa
  ESP32-S3; alguns módulos reservam pinos para flash, PSRAM, USB ou periféricos.
- **Os pinos da cabeça não têm encoder nem chave de fim de curso.** O zero do
  scanner é assumido: desligue a alimentação, posicione a cabeça no centro
  mecânico antes de cada partida e confirme que o limite configurado não
  força o mecanismo contra uma parede/cabo. Sem referência física de posição,
  passos perdidos não são detectados e o ângulo estimado pode divergir.
- Os canais A/B devem ser sinais de no máximo 3,3 V. Se o encoder emitir 5 V,
  use adaptação de nível antes de conectar à ESP32.
- Use a fonte apropriada para motores, scanner e ESP32; una os GNDs. Não
  alimente motores pelas GPIOs nem pelo regulador 3,3 V da placa. Confirme a
  tensão do conjunto do 28BYJ-48/ULN2003.
- O botão de emergência é previsto como contato normalmente fechado entre
  `GPIO_ESTOP` e GND: fechado = operação permitida; aberto = motores parados.
  Instale e teste o botão antes de habilitar o TB6612.
- Os dois VL53L0X iniciam em `0x29`; confirme que as placas expõem XSHUT e que
  cada linha está conectada ao GPIO indicado. Use pull-ups I2C externos
  apropriados.
- Calibre o bias do gyro com o robô parado, confirme o sentido dos motores e
  dos encoders e ajuste os ganhos do PI em bancada, com as rodas suspensas.

## Sequência segura para colocar em movimento

1. Complete as ligações e preencha os GPIOs e medidas reais em
   `main/robot_config.h`.
2. Compile. Ligue a placa com as rodas no ar e mantenha
   `ROBOT_MOTOR_ENABLE` em `0`.
3. Confirme o log serial, endereços/leitura dos sensores, orientação da IMU,
   contagem e sentido dos encoders, varredura e limites mecânicos da cabeça.
4. Teste o botão de emergência; depois calibre velocidades e PI com potência
   limitada e supervisão.
5. Somente quando a fiação, paradas, mecânica e calibrações estiverem validadas,
   altere `ROBOT_MOTOR_ENABLE` para `1`, recompile e faça testes controlados.

Não existe uma compilação ou um único conjunto de valores que substitua esses
testes. O controle atual é um ponto de partida para seguir paredes em pista
fechada, não um planejador de rota nem uma garantia contra colisões.

## Publicar no GitHub

O diretório `build/`, `managed_components/` e o `sdkconfig` local são gerados
pela ferramenta e ficam fora do versionamento. O manifesto, o lockfile, os
defaults e o código-fonte devem ser versionados. Crie o repositório remoto na
conta desejada e adicione seu endereço como `origin`; não inclua tokens ou
senhas no repositório.
