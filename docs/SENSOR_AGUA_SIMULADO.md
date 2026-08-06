# Sensor de contato com a água, emulado — e a confirmação de assentamento

Implementação em simulação da arquitetura de fusão descrita em `Relatório.md`:
a detecção de toque migra do acelerômetro para um sensor físico de contato, e o
desarme passa a exigir **dois** eventos, toque e assentamento.

Este documento descreve o que foi construído, como funciona, o que foi medido em
SITL e o que continua em aberto.

## 1. Por que existe

`docs/teste_inicial/RESULTS.md` e `RELATORIO_FUNCIONAMENTO.md` reprovaram a
detecção inercial de toque na água por três razões medidas (limiar variando
9.16x entre ciclos da mesma campanha, o toque nem sempre sendo o maior pico do
registro, e falso positivo com onda pequena). `Relatório.md` concluiu que a
detecção de toque precisa de um sinal físico que independa da energia do impacto.

O sensor físico ainda não existe no veículo. Esta implementação é o **stub**: um
nó que publica exatamente o tópico que o driver de hardware vai publicar, para
que toda a lógica a jusante possa ser construída e testada antes de o sensor
chegar. Quando o hardware existir, o stub sai e nada mais muda.

## 2. O que foi criado

Pacote novo `hydrone_water_sensor`, com dois nós, mais um launch novo em
`hydrone_bringup`. **Nenhum dos 5 arquivos congelados do `FROZEN.md` foi
tocado** — a ligação com a FSM é por *remap* de launch, que é configuração, não
edição (regra 1), e toda funcionalidade nova mora em nó novo (regra 4).

### `water_contact_sim` — o sensor emulado

Assina `/hydrone/odom`, compara a altura com o plano d'água e publica
`/hydrone/water_contact` (`std_msgs/Bool`) a 20 Hz.

```
z_sensor = odom.pose.position.z + z_offset_sensor
molhado  = z_sensor < z_agua
```

Sobre o ideal geométrico ele aplica os defeitos do sensor real, todos com default
`0.0` que reproduz o sensor perfeito (padrão *default-preserving*, regra 2 do
`FROZEN.md`):

| parâmetro | o que modela |
|---|---|
| `latencia_s` | atraso entre a condição física e a publicação |
| `debounce_s` | tempo mínimo no estado novo antes de aceitar a troca |
| `filme_s` | continua "molhado" por N segundos depois de sair da água |

Verificado isoladamente contra odometria sintética: com `latencia_s=0.5` as duas
bordas deslocam +0.56 s; com `filme_s=1.0` a borda de molhar fica intacta e só a
de secar atrasa +1.06 s — a assimetria real do eletrodo, que molha em
milissegundos e seca em segundos.

### `fusion_detector` — Etapas A e B

```
FLOATING_APPROACH --(contato com água)--> TOUCHED --(assentou)--> SETTLED
```

**Etapa A (toque).** Borda seco→molhado em `/hydrone/water_contact`. Publica
`/hydrone/touchdown`. É presença de água, não amplitude de impacto — por isso
cobre o pouso suave, que é o caso em que a detecção inercial falha.

**Etapa B (assentamento).** Motor abaixo de `tau_u` **e** `|roll|`/`|pitch|`
dentro de `banda_graus`, sustentados por `t_settle`. Publica
`/hydrone/settled`. Não exige estacionaridade total, que é o que o detector
nativo do ArduPilot exige e que a onda impede num casco que boia.

**O desarme é disparado por `/hydrone/settled`, nunca por `/hydrone/touchdown`.**
A seção 4 explica por que essa distinção não é teórica.

### `maneuver_sitl_water.launch.py`

Cópia de `maneuver_sitl.launch.py` que sobe os dois nós novos e aponta a
assinatura de `/hydrone/land_detected` da FSM congelada para `/hydrone/settled`.

O `land_detector` inercial continua subindo e publicando normalmente, agora sem
decidir nada. Como o `data_logger` congelado já grava `land_det.csv`, **cada
corrida produz de graça a comparação lado a lado** entre o que o detector
inercial teria dito e o que a fusão disse.

Argumentos: `fcu_url`, `t_settle`, `z_agua`.

## 3. Como rodar

Ambiente desta máquina tem três armadilhas, todas resolvidas pelos comandos
abaixo: o CMake pega o Python do miniconda (que não tem `catkin_pkg`), o
`python3` padrão é 3.13 enquanto o ROS Humble é 3.10, e o CMake cacheia o Python
errado depois de uma falha.

```bash
# workspace
mkdir -p ~/hydrone_ws/src
ln -s ~/Documents/hydrone/Hydrone_Autonomy/src/* ~/hydrone_ws/src/

# build (apagar build/ install/ log/ antes, se já falhou uma vez)
env -i HOME=$HOME PATH=/usr/bin:/bin bash -c '
  source /opt/ros/humble/setup.bash
  cd ~/hydrone_ws
  colcon build --symlink-install --cmake-args -DPYTHON_EXECUTABLE=/usr/bin/python3.10'
```

Terminal A, o SITL (ambiente normal — o MAVProxy vive no Python do conda):

```bash
cd ~/Documents/ardupilot_dds_ws/src/ardupilot
Tools/autotest/sim_vehicle.py -v ArduCopter --console --map
```

Terminal B, a stack ROS (ambiente limpo):

```bash
env -i HOME=$HOME PATH=/usr/bin:/bin DISPLAY=$DISPLAY bash -c '
  source /opt/ros/humble/setup.bash
  source ~/hydrone_ws/install/setup.bash
  ros2 launch hydrone_bringup maneuver_sitl_water.launch.py'
```

A ponte usa `pymavlink` direto (`udpin:0.0.0.0:14550`), então **MAVROS não é
necessário** — só o SITL. Rodando o SITL com `--no-mavproxy`, passe
`fcu_url:=tcp:127.0.0.1:5760`.

**A FSM precisa subir com o SITL já quente.** Se a stack subir junto com a ponte,
a FSM vê telemetria obsoleta, cai em FAILSAFE e não recupera. Isso acontece nos
dois launches igualmente, não é do sensor.

Para conferir que o remap pegou:

```bash
ros2 node info /fsm_maneuver     # deve assinar /hydrone/settled
```

## 4. O que foi medido em SITL (2026-08-05)

### A Etapa B não é refinamento, é obrigatória

Ligando `/hydrone/water_contact` **direto** na FSM, o desarme é comandado no
instante do toque e o ArduPilot recusa — ele só aceita quando o próprio critério
de pousado dele fecha, cerca de 2 s depois. A FSM congelada não verifica se o
desarme foi aceito, então segue para o ciclo seguinte e trava.

| configuração | desarmes reais do FCU |
|---|---|
| baseline (`maneuver_sitl.launch.py`, detector inercial) | 8 em 9 armes |
| sensor de contato ligado direto na FSM | **0** (`armed=1` em 1196/1196 amostras) |
| sensor + Etapa B | 7 em 8 armes, encadeando sozinho |

Sequência estável, repetida em 10 ciclos: `TOUCHED` → **2.00 s** → `SETTLED` →
desarme real do ArduPilot em ~15 ms.

Isto é a confirmação empírica do que `Relatório.md` já argumentava: *"motor
cortado não é o mesmo que assentado com segurança"*. Saber que encostou não
autoriza desarmar.

### Dois modos de falha do sensor que a simulação pegou sozinha

**Plano d'água em `z=0.0` dá falso negativo.** No SITL o veículo repousa em
z=+0.016 m e o toque só encosta em z=+0.0018 m — nunca cruza zero, e o sensor
nunca molha. Default passou para `z_agua=0.05`, que corresponde ao pad do sensor
a 5 cm acima do ponto mais baixo do casco.

**Toque é uma borda, não um nível.** Parado na água o sensor lê "molhado" para
sempre. Sem essa guarda, a Etapa A trava antes da decolagem e a FSM desarma no
ar. E rearmar o ciclo pelo desarme trava a FSM em LAND, esperando um toque que
não pode mais acontecer — o rearme correto é quando o veículo **sai** da água.

Este segundo caso é exatamente o defeito previsto para o sensor físico real
("fica molhado, não reseta"). Ele apareceu sozinho na simulação, que é
precisamente o que ela serve para fazer.

## 5. Limitações

- **O SITL não tem água.** Não há superfície, empuxo nem onda; o plano d'água é
  uma altura que o nó define e o veículo pousa em solo rígido. Isto valida
  encanamento e lógica — contrato de tópicos, máquina de estados, desarme — e
  **não** valida detecção física. Mesmo limite que o `PLANO_TESTES_DETECTOR_HW.md`
  declara para o HIL.
- **Nenhum parâmetro é medida de campo.** `t_settle=2.0` está calibrado contra o
  critério de pousado do ArduPilot em solo rígido; `banda_graus=15.0` vem do
  Teste Inicial e tem margem fina conhecida (oscilação de 13.6° em `log_37_c2`, a
  1.4° de encostar na banda); `z_agua=0.05` é geometria de simulação. Os valores
  de água saem da bancada e da fase de água controlada.
- **A latência não é comparável com os 1.449 s publicados.** O que se mede aqui é
  latência de encanamento sobre um sensor geométrico, não detecção física. A
  baseline nesta máquina deu mediana 1.981 s (n=8) contra os 1.449 s congelados —
  setup e referência de toque diferentes, não contradição.
- **Os defeitos do sensor emulado não têm valor medido.** `latencia_s`,
  `debounce_s` e `filme_s` existem para serem *varridos em faixa*, produzindo o
  requisito "a lógica aguenta até X" — que é informação útil para a compra do
  sensor. Fixá-los em valor pontual antes da bancada seria inventar número.

## 6. Próximos passos

1. **Bancada do sensor real** — balde e vídeo a 240 fps, 20-30 mergulhos em
   velocidades diferentes. Sai a distribuição de latência de molhamento, que é o
   único termo dominante e desconhecido.
2. **Varredura dos defeitos** com o stub, medindo até onde a lógica de fusão
   aguenta latência, repique e filme residual.
3. **Estado de mar**, repetindo a varredura de `sim_estado_mar.csv` com o sensor
   de contato, para obter o número comparável: o inercial degrada a partir de
   ~4° sintéticos; o de contato aguenta quanto?
4. **Critério de assentamento na água**, que continua sendo a decisão em aberto
   do `Relatório.md` — banda de atitude e `T_settle` reais.
