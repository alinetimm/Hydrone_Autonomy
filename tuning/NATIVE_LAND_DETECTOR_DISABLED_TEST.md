# Teste: LAND_DETECTOR nativo do ArduPilot desabilitado

**Data:** 2026-07-13 · **Ambiente:** ArduPilot SITL (ArduCopter V4.6.3, `92b0cd78`) + ROS 2 Jazzy, Camada 1 (`hydrone_maneuver` + `hydrone_bridge_ardupilot`)

## Pergunta

O ArduCopter não expõe um parâmetro (`LAND_TYPE` não existe no firmware; o detector de pouso é
puramente algorítmico, sem chave liga/desliga via `param set`). Para simular "detector nativo
desligado" a forma equivalente é neutralizar a condição de disparo em
`ArduCopter/land_detector.cpp`. Perguntas a responder:

1. Com o detector nativo forçado a nunca disparar, o veículo pousa fisicamente mas o ArduPilot
   não declara `landed`?
2. Nesse cenário, o nosso `land_detector.py` (variância de az + gate de motor) ainda funciona?

## Método

Patch de uma linha em `ArduCopter/land_detector.cpp:145` (revertido ao final do teste):

```cpp
if (false && motor_at_lower_limit && throttle_mix_at_min && !large_angle_request &&
    !large_angle_error && accel_stationary && descent_rate_low && rangefinder_check && WoW_check) {
```

O `false &&` impede para sempre que `land_detector_count` incremente e que
`set_land_complete(true)` seja chamado enquanto armado — equivalente a "desligar" o detector
nativo sem tocar em nenhum parâmetro (porque não existe parâmetro para isso).

Rebuild do SITL (`./waf copter`), `land_detector.py` sincronizado com a versão calibrada do
`Hydrone_Autonomy` (fix do gate de motor e do latch, ver README), ciclo completo executado via
`ros2 launch hydrone_bringup maneuver_sitl.launch.py` (`target_alt=2.0`, `hover_s=5.0`). Um
segundo cliente MAVLink (`udpin:0.0.0.0:14551`) foi conectado em paralelo à ponte ROS 2 para
observar o estado do ArduPilot **independente** do contrato `/hydrone/*` — `HEARTBEAT.base_mode`,
`EXTENDED_SYS_STATE.landed_state` e `COMMAND_ACK` brutos.

## Linha do tempo observada

Referência única: `t=0` é o instante de `PREFLIGHT -> ARMED` do voo real do ciclo. Eventos da
FSM vêm do log do `ros2 launch`; eventos MAVLink vêm do segundo cliente conectado em paralelo à
ponte, alinhado ao relógio da FSM pelo instante do primeiro `armed=True` (offset determinístico,
com ~0.1-0.2s de folga por latência de rede/ack — não afeta a ordem dos eventos, só a casa
decimal).

| t (s) | Fonte | Evento |
|---|---|---|
| 0.00 | FSM | `PREFLIGHT -> ARMED` |
| 0.20 | FSM | `ARMED -> TAKEOFF` |
| 3.6 | MAVLink | `EXTENDED_SYS_STATE landed_state=TAKEOFF` |
| 6.6 | MAVLink | `EXTENDED_SYS_STATE landed_state=IN_AIR` |
| 7.60 | FSM | `TAKEOFF -> HOVER` (alt=2.0m atingida) |
| 12.65 | MAVLink | `HEARTBEAT mode=LAND` (`MAV_CMD_NAV_LAND` efetivado) |
| 12.70 | FSM | `HOVER -> LAND` (após 5s de hover) |
| 13.1 | MAVLink | `EXTENDED_SYS_STATE landed_state=LANDING` |
| 17.0 | MAVLink | **`STATUSTEXT: SIM Hit ground at 0.495736 m/s`** — contato físico real, gerado pelo motor de física do SITL, não pela lógica de detecção |
| 19.18 | `land_detector` | **`POUSO DETECTADO \| var(az)=0.0000 u_med=0.154`** — nosso detector dispara ~2.1s após o toque |
| 19.20 | FSM | `LAND -> DISARMED` (publica `cmd/arm=False` e transiciona **sem checar confirmação**) |
| ~19.2 | MAVLink | **`COMMAND_ACK command=400 (ARM_DISARM) result=4 (FAILED)`** — ArduPilot **recusa** o desarme, quase simultâneo à transição acima |
| 19.26 | MAVLink | `HEARTBEAT mode=GUIDED` (FSM já reiniciou o ciclo e reenviou modo) |
| 19.30 | FSM | `DISARMED -> PREFLIGHT` |
| 19.50 | FSM | `PREFLIGHT -> ARMED` (`armed` real nunca tinha caído; MAVLink aceita trivialmente por já estar armado) |
| 19.56 | MAVLink | `COMMAND_ACK command=22 (NAV_TAKEOFF) result=4 (FAILED)` — segundo takeoff também recusado |
| 19.60 | FSM | `ARMED -> TAKEOFF` |
| 19.62 | MAVLink | `EXTENDED_SYS_STATE landed_state=IN_AIR` (nunca retorna a `ON_GROUND` a partir daqui) |
| 19.6 → fim da captura (+130s) | tudo | **estado estático**: `armed=1`, `mode=GUIDED`, `land_detected=1` continuamente, nenhuma nova transição de FSM (confirmado em `armed.csv`, `mode.csv`, `land_det.csv`) |

## Resultado

**Pergunta 1 — sim.** O veículo toca o solo fisicamente (`SIM Hit ground at 0.495736 m/s`,
mensagem gerada pelo motor de física do SITL) mas `EXTENDED_SYS_STATE.landed_state` nunca retorna
a `ON_GROUND` e `ap.land_complete` nunca vira `true` enquanto armado — o detector nativo está de
fato neutralizado.

**Pergunta 2 — sim, mas com uma falha séria exposta.** O `land_detector.py` funciona exatamente
como esperado: ele não lê `ap.land_complete` nem `EXTENDED_SYS_STATE` em nenhum ponto do contrato
(`/hydrone/imu` e `/hydrone/motor_out` vêm de `SCALED_IMU`/`SERVO_OUTPUT_RAW` via MAVLink, não do
estado interno de pouso do firmware) — então ele detecta o toque corretamente e publica
`land_detected=True` ~2s depois do impacto real, com a mesma assinatura (`var(az)≈0`,
`u_med<tau_u`) validada nos 30/30 runs do conjunto de validação.

Só que a FSM **não sobrevive** ao cenário: `fsm_maneuver.py` (estado `LAND`) publica
`cmd/arm=False` e transiciona para `DISARMED` **sem checar o `COMMAND_ACK`** do MAVLink. O
ArduPilot recusa esse desarme porque `AP_Arming_Copter::disarm()` bloqueia desarme via
GCS/companion computer quando ainda acha que está voando:

```cpp
// AP_Arming.cpp:788-793
if (do_disarm_checks &&
    AP_Arming::method_is_GCS(method) &&
    !copter.ap.land_complete) {
    return false;
}
```

Isso não é um bug introduzido pelo patch de teste — é uma checagem de segurança padrão do
ArduPilot ("não permitir desarme via mavlink se achamos que estamos voando"), só que com o
detector nativo forçado a nunca setar `land_complete=true`, ela vira permanente em vez de
ocasional. Resultado em cascata:

1. Veículo real continua **armado, em GUIDED, parado no chão** (motores em idle).
2. A FSM, achando que desarmou, reinicia o ciclo (`auto_start=True`): `PREFLIGHT -> ARMED`
   (aceito trivialmente — MAVLink retorna `ACCEPTED` porque já estava armado) `-> TAKEOFF`.
3. O segundo `MAV_CMD_NAV_TAKEOFF` é recusado (`result=4`) por `Mode::do_user_takeoff()`
   (`ArduCopter/takeoff.cpp:23`): `if (!copter.ap.land_complete) { // can't takeoff again! return false; }`.
4. A FSM fica **travada permanentemente em `TAKEOFF`**: a guarda de altitude
   (`|z − target_alt| < eps_alt`) nunca é satisfeita porque o comando de subida real foi
   recusado, então nunca sustenta `t_settle` para ir a `HOVER`. Confirmado estático por >130s de
   captura (`armed.csv`, `mode.csv`, `land_det.csv` sem nenhuma mudança).

## Conclusão

O detector de pouso próprio é robusto à ausência do detector nativo do ArduPilot — ele não
depende dele em nenhum ponto do pipeline. Mas essa independência **não é suficiente** para tornar
o sistema robusto de ponta a ponta: o passo final do ciclo (`LAND -> DISARMED`) depende de um
comando MAVLink que o próprio ArduPilot pode recusar por razões alheias ao nosso detector, e a
FSM não tem hoje nenhuma forma de perceber essa recusa. Isso confirma e concretiza, com um
cenário real e reproduzível, a limitação já registrada no README ("Desarme real vs. interno... A
FSM não verifica confirmação do comando") — aqui o cenário de detector nativo desabilitado é o
que torna essa falha permanente em vez de ocasional.

**Ação recomendada (não aplicada neste teste, é mudança de código):** `fsm_maneuver.py` deveria
tratar `/hydrone/armed` como fonte de verdade para a transição `LAND -> DISARMED` (aguardar
`self.armed == False` após publicar o comando, com timeout/retry) em vez de transicionar
otimisticamente ao publicar o comando.

## Ambiente revertido

O patch em `ArduCopter/land_detector.cpp` foi revertido (`git checkout --`) e o SITL recompilado
(`./waf copter`) ao final deste teste — o detector nativo está de volta ao comportamento padrão
para os próximos runs.
