# Firmware ASAPBOT — ESP32-S3 / ESP-IDF

Firmware de navegação diferencial para dois motores RK 370CA-15370 com TB6612FNG,
encoders em quadratura, BMI160, dois VL53L0X e cabeça com servo SG5010 e encoder
externo. As tarefas usam os dois núcleos do ESP32-S3.

> **Partida autônoma habilitada.** Após as verificações de sensores e a varredura
> inicial da cabeça, o firmware pode comandar as rodas automaticamente.
> `ROBOT_MOTOR_ENABLE` está em `1`; ao gravar e alimentar a placa, o robô poderá
> se mover sem outro comando. O limite configurado é `0.08 m/s` (ou `0.03 m/s`
> se o ToF traseiro falhar). A compilação não valida a fiação, a velocidade real,
> os limites mecânicos nem o comportamento do robô.

## Compilar e gravar

- Projeto preparado para ESP-IDF 6.x e alvo ESP32-S3.
- O Component Manager obtém os componentes BMI160 e VL53L0X descritos no
  manifesto.
- O binário de aplicação é `build/asapbot_firmware.bin`.
- No terminal ESP-IDF, a partir desta pasta, compile com `idf.py build`. Para
  gravar use `idf.py -p COMx flash`, substituindo `COMx` pela porta serial
  correta. Para gravar e abrir o monitor serial, use
  `idf.py -p COMx flash monitor`.
- Compilar não grava a placa. Depois da gravação, `idf.py -p COMx monitor`
  mostra a telemetria e os estados do firmware.

## Pinagem física confirmada

Os números abaixo seguem `datasheety/Pinos ESP32.txt`.

| Componente | GPIO ESP32-S3 |
| --- | --- |
| TB6612 roda esquerda: PWMA / AIN1 / AIN2 | 1 / 2 / 42 |
| TB6612 roda direita: PWMB / BIN1 / BIN2 | 48 / 47 / 21 |
| Encoder roda esquerda: A / B | 4 / 5 |
| Encoder roda direita: A / B | 6 / 7 |
| BMI160: SDA / SCL | 10 / 9 |
| VL53L0X frontal: SDA / SCL | 10 / 9 |
| VL53L0X traseiro: SDA / SCL | 13 / 12 |
| SG5010: sinal PWM | 15 |
| Encoder da cabeça: A / B | 40 / 39 |

O BMI160 e o ToF frontal compartilham o barramento I2C em GPIO 9/10. O ToF
traseiro usa o outro controlador I2C em GPIO 12/13; assim, os dois VL53L0X podem
permanecer no endereço padrão `0x29`. O firmware não usa os pinos GPIO1 dos
ToFs nem os pinos de interrupção do BMI160.

O `STBY` do TB6612 tem corte físico externo, conforme informado, e não é
controlado por um GPIO do ESP32. `ROBOT_ESTOP_ENABLE` fica em `0`, pois não há
entrada de emergência indicada na pinagem. O corte externo precisa interromper
fisicamente `STBY` ou a alimentação do driver e deve ser testado antes de
qualquer ensaio com rodas no chão.

## Sequência de inicialização implementada

1. PWM das rodas inicia em zero; encoders A/B são configurados sem pulsos de
   movimento para as rodas.
2. O SG5010 recebe o comando central. **A cabeça precisa estar centralizada
   manualmente antes de ligar**; o encoder incremental não sabe sua posição
   absoluta após desligar.
3. BMI160 e ToFs são inicializados. O firmware tenta obter cinco leituras ToF
   válidas de cada sensor e registra a mediana. Sem o ToF frontal válido, a
   movimentação das rodas permanece bloqueada. Se o traseiro falhar, o modo
   degradado limita a velocidade a `0.03 m/s`.
4. Com robô e cabeça parados, o firmware estima os biases X/Y/Z do giroscópio por
   aproximadamente 3 segundos. Se detectar movimento ou dispersão excessiva,
   repete a coleta até três vezes; se não estabilizar, aborta a inicialização
   mantendo as rodas paradas. A navegação usa o bias Z para a estimativa de yaw.
   A pose inicial do mapa é `(0,0,π/2)`: norte é o eixo `+Y` e a frente do robô
   deve estar fisicamente alinhada ao norte convencional do desenho da pista.
   Isso é uma referência relativa de partida, não uma leitura de bússola.
5. A cabeça faz uma varredura inicial de ±45°. O encoder da saída do servo
   verifica se ela alcança as posições comandadas; falha de acompanhamento
   mantém a tração bloqueada.
6. Durante a navegação, a cabeça oscila ±20° e faz varreduras até ±80° em baixa
   velocidade ou periodicamente. Leituras ToF inválidas são descartadas.
7. O controle local mantém o robô entre paredes e limita velocidade por
   obstáculos; o EKF combina encoder/IMU e correções ToF. O mapa completo de
   uma volta e seu perfil cíclico continuam armazenados apenas em RAM.
   A telemetria também informa o estado atual. Inclinação persistente, impacto
   detectado pelo acelerômetro, rotação inesperada, falha de saída PWM e
   ausência/inversão persistente de pulsos dos encoders das rodas param a
   tração e registram falha. A cabeça para e bloqueia a tração se o encoder
   incremental deixar de acompanhar a posição comandada.
8. Em uma aproximação frontal de até `0.30 m`, o firmware para, mede os setores
   laterais com três amostras medianizadas e escolhe o lado com maior distância
   livre que também exceda a largura do robô com margem. Gira 90° no próprio
   eixo usando o yaw do BMI160, recentraliza a cabeça, descarta a nuvem antiga
   e só retoma após reencontrar as duas paredes.
9. Se o seguimento de paredes perder validade ou exceder os erros de posição/
   orientação por 1,5 s, a rota reserva segue os comprimentos retos medidos,
   usa odometria dos encoders e yaw da IMU para executar os giros de 90°, e
   limita a velocidade a `0.03 m/s`. A reserva para se não conseguir localizar
   o robô no trajeto, se o erro lateral ultrapassar `0.45 m`, se faltar IMU/ToF
   frontal ou se houver falha de encoder/motor. Na última distância medida,
   para as rodas.

   O teste de movimento dos encoders das rodas no boot foi omitido para não
   deslocar o robô; a supervisão começa quando a navegação comanda movimento.
   Uma falha do ToF frontal bloqueia a tração porque o traseiro, montado em
   sentido oposto e limitado a ±80° de varredura, não observa a direção frontal.
   Falha apenas do ToF traseiro habilita velocidade reduzida.

## Valores conhecidos e hipóteses

- Rodas: diâmetro de 60 mm; distância entre centros de 110 mm.
- Encoders das rodas: 32 linhas por volta do eixo do motor, decodificação em
  quadratura x4; conforme corrigido, são necessárias 23 voltas do motor para
  uma volta da roda. Isso equivale nominalmente a 2.944 contagens por volta da
  roda. A velocidade usa o intervalo entre pulsos para evitar os picos da
  amostragem de 10 ms; a conversão final ainda depende da resolução real do
  encoder e da relação mecânica montada.
- Encoder da cabeça: 898 linhas por volta do eixo de saída do servo, quadratura
  x4, sinais informados como 3,3 V.
- BMI160: endereço `0x69`.
- SG5010: datasheet informa curso de 180° e alimentação entre 4,8 e 6,6 V. O
  PWM de 50 Hz, pulso central de 1500 µs e faixa de 1000–2000 µs são valores
  iniciais usuais, não especificados no datasheet fornecido. O movimento é
  limitado por software a ±80°; verifique os limites mecânicos da montagem.
- Encoder das rodas também foi informado como 3,3 V. Confirme GND comum e não
  conecte sinais de 5 V diretamente aos GPIOs.
- A cabeça é inicializada com ângulo relativo zero, assumindo centralização
  manual. Não há fim de curso na ligação final.

## O que os datasheets não resolvem

O modelo RK 370CA-15370 e a relação informada entre motor e roda permitem
converter contagens em distância nominal, mas não determinam a relação
PWM–velocidade sob a carga, bateria e atrito reais. `Dmin`, `K_ESC` e ganhos
PID permanecem valores de partida; os valores finais exigem ensaio controlado
com as rodas suspensas.
Por isso, a rampa de velocidade não garante por si só uma velocidade física
segura. O TB6612FNG também não fornece ao firmware um sinal de diagnóstico de
falha, e não há medição de tensão da bateria na pinagem.

O teste automático de pulsos das rodas foi omitido para evitar movimento
inesperado durante o boot. As falhas de encoder das rodas precisam ser
verificadas em bancada antes de habilitar a tração. O bias do gyro é estimado
automaticamente; isso não calibra os motores, a geometria, a posição do ToF nem
o centro mecânico do servo.

## Rota reserva e limites da estratégia

O modo principal centraliza entre paredes e, nas curvas, escolhe a maior
distância lateral que passe o limite mínimo. Se esse seguimento se perder por
tempo persistente, o modo reserva usa a sequência de trechos retos confirmada
para o caminho central. O mapa começa em `(0,0)`, com norte em `+Y`; o robô
parte apontado para norte e o primeiro segmento segue ao norte:

`176,5; 57; 175; 57,5; 57,5; 59; 57,5; 89; 87; 57; 116; 118; 57,5; 118; 57; 118 cm.`

Após cada trecho, exceto o último, a sequência de giros é:
`esquerda, esquerda, direita, direita, direita, esquerda, esquerda, esquerda,`
`direita, direita, direita, esquerda, esquerda, direita, direita.`

As distâncias são em centímetros. A medida `29,5 cm` foi descrita como a
distância da parede até a entrada da abertura; ela não foi incluída como trecho
percorrido na sequência de 16 segmentos confirmada e codificada. Se essa medida
representar também um segmento que o centro do robô deve percorrer, a rota
reserva precisa ser atualizada para incluí-lo. A rota reserva termina e para na
extremidade do último segmento programado. O modo principal não reconhece o
quadriculado de chegada e continua até a parada manual.

O robô mede 13 × 11 cm; uma rotação no próprio eixo varre aproximadamente uma
diagonal de 17 cm. As dimensões e medidas são fornecidas pelo usuário, mas
trajeto e controle ainda não foram testados fisicamente. O limite de `0.30 m`
inicia a varredura de curva e `0.20 m` é a folga mínima para considerar uma
saída; ambos são configuráveis. A rota reserva ainda depende de escala correta
dos encoders, da IMU e de partida na posição/orientação indicadas. Em caso de
erro de localização maior que o limite, o firmware para em vez de adivinhar.
Faça o primeiro ensaio supervisionado e mantenha o corte físico acessível.

Não há entrada de tensão da bateria nem sinal de diagnóstico do TB6612 na
pinagem atual; essas falhas não podem ser verificadas pelo firmware. O detector
de impacto usa a variação do módulo da aceleração em relação à gravidade e é
uma proteção heurística, não um sensor de colisão certificado.

## Antes da primeira partida autônoma

1. Verifique a pinagem real e teste o corte físico do `STBY`.
2. Alimente motores e servo por fontes apropriadas, com GND comum; não use os
   GPIOs ou o regulador da placa para alimentar cargas.
3. Faça a primeira partida em uma área livre, com o robô supervisionado e o
   corte físico acessível. A tração inicia sozinha quando as verificações de
   sensores passam; não há autoteste de movimento das rodas.

Os valores de deadzone, `K_ESC` e PID são referências nominais, não calibradas
automaticamente. O bias do giroscópio é estimado no boot, mas isso não estima a
relação PWM–velocidade, a geometria ou o centro mecânico do servo. O firmware é
um ponto de partida para seguir uma pista/corredor; não garante evitar colisões
nem é um sistema certificado de segurança.
