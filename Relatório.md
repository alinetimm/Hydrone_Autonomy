# Arquitetura de detecção de toque na água por fusão

Projeto Hydrone (FINEP/FURG). Documento de projeto que reencaminha o detector de pouso em água de detecção pura por IMU para fusão com sensor físico de contato. Base de evidência em `docs/teste_inicial/RELATORIO_FUNCIONAMENTO.md` e nas figuras F1, F4b e F5 do Teste Inicial.

## O que o Teste Inicial provou

O detector inercial procura um pico de impacto. O Teste Inicial mostrou que esse pico existe no dado real de água, inclusive no pouso suave, mas não é separável do ruído de voo de forma confiável, e o detector quebra com agitação pequena. A detecção inercial não é fonte confiável de toque na água. Isso não é conjectura, são três fatos medidos.

O limiar de detecção varia mais de nove vezes entre dois ciclos de água da mesma sessão. No ciclo suave (`log_37_c1`) o limiar calibrado no próprio ruído de voo é 31.42, no ciclo firme (`log_37_c2`) é 3.43. O pico do toque do `log_37_c1` é real, mas fica abaixo de um evento de voo mais forte no mesmo registro, então qualquer limiar de amplitude que pegue o toque também dispara no voo. Um detector de impacto é, no fundo, um detector do maior solavanco, e quando o maior solavanco não é o toque, ele erra por construção. Um limiar que varia nove vezes entre pousos vizinhos é não confiável por construção.

Um limiar adaptativo não recupera o caso ruim. Testado de forma causal, com o piso de ruído estimado por janela deslizante que precede o instante avaliado, nenhuma das 24 combinações separou o toque do `log_37_c1` sem disparar antes no voo. A versão não causal, que usa a estatística do voo inteiro e portanto olha o futuro que um detector ao vivo não teria, também não recuperou o ciclo em nenhuma das 4 combinações. A não separabilidade é intrínseca à feature nesse ciclo, não um artefato de janela ou de calibração.

O detector de impacto dispara falso positivo com onda pequena. Na varredura de estado de mar, a taxa de falso positivo na água salta para 1 a partir de cerca de 4 graus de amplitude de oscilação, contra cerca de 19 graus no solo. Falso positivo de toque acontece com o veículo ainda no ar, que é o modo de falha mais perigoso.

O pouso suave é o caso operacional alvo, o veículo desce aos poucos e transiciona de meio de forma controlada. É justamente o regime de menor energia de toque, onde a razão sinal-ruído é pior e a detecção inercial é menos confiável.

## Consequência de projeto

A detecção de toque não pode depender só da amplitude inercial. Ela precisa de um sinal físico que independa da energia do toque e do estado de mar. O detector inercial não é descartado, muda de papel, de fonte primária para confirmação de toque com energia e redundância.

A arquitetura não aposta em "todo pouso será suave". Ela cobre os dois regimes, com o sensor físico como fonte primária porque é o único que não depende de separar o toque do ruído de voo nem sobrevive a onda pequena. O contato com a água é presença, não amplitude, então não tem o problema de razão sinal-ruído nem de falso positivo por agitação que a Etapa A inercial tem.

## Três sinais, três papéis

O detector passa a compor três sinais, cada um com uma função distinta, e nenhum deles sozinho decide o desarme.

Sinal de toque, fonte primária. Um sensor físico de contato com a água, de molhamento ou condutividade, no ponto mais baixo do casco. Dá o instante binário de "encostou na água" sem depender de energia de impacto. É o sinal que cobre a transição suave.

Confirmação de toque com energia, redundância. A feature de impacto do IMU (`acc_dev_from_g_max`), que dispara só quando há energia. Cobre pouso firme e emergência, e serve de redundância se o sensor físico falhar num toque com impacto. O `land_detector.py` congelado permanece intacto e vira uma das entradas dessa camada, não a decisão.

Confirmação de assentamento, gatilho do desarme. O sinal que decide que o veículo está estável o suficiente para desarmar o sistema aéreo e transferir para o ArduSub. Este é o ponto mais delicado, tratado na seção seguinte.

## Confirmação de assentamento, o problema entre dois extremos

O Teste Inicial mediu que os dois candidatos óbvios estão errados em direções opostas.

O gate de motor cai abaixo de τu em menos de 1 s nos dois ciclos de água. É rápido e otimista. Motor cortado não é o mesmo que assentado com segurança num casco que boia, e desarmar cedo demais na água é o veículo instável antes de estar estável.

O detector nativo do ArduPilot (`LDET.Count`) nunca confirma nos ciclos de água, ele reseta repetidamente porque exige estacionaridade que a onda impede. É conservador ao ponto de nunca disparar. Um casco de flutuabilidade positiva arfa e rola por construção, então o critério de "parado" do firmware não se aplica.

O assentamento seguro para transição de meio não é "parado", é "flutuando de forma estável e não prestes a virar". O critério certo fica entre os dois extremos, atitude dentro de uma banda segura (`|roll|` e `|pitch|` abaixo de um limite) com motor já cortado, sustentado por `T_settle`, sem exigir estacionaridade total. A amplitude de oscilação de atitude decaindo para dentro de uma banda, em vez de crescendo, distingue assentamento de tombamento. O passo offline no `log_37_c2` mede se esse critério confirma em tempo razoável sem exigir a estacionaridade que a onda nega.

## Lógica de fusão

O detector de fusão é um nó ROS 2 novo que consome os sinais físicos e inerciais e produz dois eventos, toque e assentamento, que alimentam o árbitro de meio (`WATER_ENTRY` do Marco B).

```
FLOATING_APPROACH
  │  contato_fisico = molhado   OU   impacto_IMU > τ_impact
  ▼
TOUCHED  (registra a fonte: fisico, impacto, ou ambos)
  │  assentamento_confirmado sustentado por T_settle
  │  (atitude em banda segura E motor cortado)
  ▼
SETTLED
  │
  ▼
desarma ArduCopter  →  transfere para ArduSub
  
  ABORT ◄── timeout de TOUCHED sem assentar, ou atitude fora da banda segura
```

As checagens cruzadas entre os sinais dão diagnóstico, não só deteção.

| Contato físico | Impacto IMU | Interpretação | Ação |
|---|---|---|---|
| molhado | sem energia | pouso suave, caso operacional | segue pelo contato físico |
| molhado | com energia | pouso firme, alta confiança | segue, ambos concordam |
| seco | com energia | impacto sem contato (respingo, pássaro, ruído) | não trata como toque, registra |
| seco | sem energia | ainda no ar | permanece em FLOATING_APPROACH |

O caso que o Teste Inicial expôs é a primeira linha, molhado com pouca energia, onde o pico do toque não separa do ruído de voo e o detector inercial sozinho falha. O sensor de contato resolve essa linha porque não depende de energia.

## Seleção de sensor, para o grupo de prototipagem

Duas opções, e a recomendação é usar as duas em papéis distintos, porque uma já deve estar no veículo.

Sensor de condutividade ou molhamento, para o instante do contato. Dois eletrodos expostos no ponto mais baixo do casco, o circuito fecha ao molhar. Custo baixo, resposta rápida, saída binária. Precisa de posicionamento no ponto que toca a água primeiro, eletrodos resistentes à corrosão em água salgada e doce, e tratamento de repique. Leitura por GPIO ou ADC.

Sensor de pressão e profundidade, para confirmar imersão. A fase subaquática com ArduSub já exige um sensor de profundidade para o controle de profundidade, então ele provavelmente já está no projeto do veículo. A transição ar-água é um degrau de pressão, e uma leitura de profundidade positiva pequena confirma imersão parcial. Isso significa que o sinal de confirmação de imersão pode não custar hardware novo, ele reusa o sensor que o ArduSub já precisa. A ressalva é a posição de montagem, um sensor no topo do casco só molha quando o veículo afunda mais, então ele confirma imersão progredindo, não o primeiro contato. Por isso a condutividade cobre o instante do toque e a profundidade cobre a progressão.

A fusão dos dois é mais forte que qualquer um sozinho. Condutividade dá o instante, profundidade dá a confirmação de que a imersão está acontecendo como esperado, e a discordância entre eles é diagnóstico.

## Caminho de integração e contrato de tópicos

O detector de fusão preserva o congelamento. Os arquivos congelados não são tocados, tudo é nó novo e tópico novo. O `land_detector.py` continua publicando `/hydrone/land_detected`, que passa a ser uma das entradas do nó de fusão em vez da decisão.

Entradas novas no contrato, publicadas por um companion computer ou microcontrolador auxiliar que lê os sensores físicos.

```
/hydrone/water_contact   std_msgs/Bool      sensor de condutividade, molhado
/hydrone/depth           std_msgs/Float32   profundidade, degrau ar-água
```

Saídas do nó de fusão, consumidas pelo árbitro de meio.

```
/hydrone/touchdown       std_msgs/Bool      evento de toque fundido
/hydrone/settled         std_msgs/Bool      confirmação de assentamento
```

Entradas que o nó de fusão consome do contrato existente.

```
/hydrone/land_detected   std_msgs/Bool      impacto IMU, redundância (nó congelado)
/hydrone/imu             sensor_msgs/Imu    feature de impacto direta
/hydrone/motor_out       Float32MultiArray  gate de motor
/hydrone/odom            nav_msgs/Odometry  atitude para a banda de assentamento
```

O sensor de condutividade lido por um microcontrolador auxiliar que publica em `/hydrone/water_contact` mantém o sinal dentro do contrato `/hydrone/*` e fora do firmware, o que evita depender do ArduPilot para ler um sensor arbitrário. O sensor de profundidade, sendo o mesmo do ArduSub, pode ser lido pelo firmware e exposto por uma ponte.

## O que muda no trabalho congelado

Nada muda no `land_detector.py` nem na sua validação em SITL. O que ele é, um detector de impacto validado em SITL, continua valendo. O que muda é o papel dele na missão, de fonte única para redundância de pouso com energia. Os 120 ciclos continuam sendo o que sempre foram, resultado de SITL. A evidência do artigo não é derrubada, a suposição de que ela cobre o pouso operacional em água é que foi corrigida pelo dado real.

## Requisitos de hardware, perguntas para o grupo de prototipagem

Estas decisões têm prazo, porque o sensor precisa estar no veículo antes da fase de água controlada, e sensor tem compra, vedação, integração e leitura.

Qual sensor de condutividade ou molhamento cabe no ponto mais baixo do casco do Hydrone J, com eletrodos que resistam a água salgada e doce.

O sensor de profundidade da fase ArduSub já está especificado, e onde ele fica montado, para saber se ele confirma imersão progredindo ou só profundidade maior.

Como cada sensor é lido, por GPIO ou ADC do Pixhawk, por companion computer, ou por microcontrolador auxiliar publicando em ROS 2.

Qual o prazo de compra e integração de cada um, para saber se cabe antes do marco de setembro.

## Decisões em aberto

O critério exato de assentamento seguro, banda de atitude e `T_settle`, sai do passo offline no `log_37_c2` e é confirmado na água controlada.

A não confiabilidade da detecção inercial na água apoia-se em uma sessão de dois ciclos mais as simulações sintéticas de energia e estado de mar. A água controlada confirma com hipóteses diretas, o limiar de detecção varia entre pousos, e o detector dispara falso com onda a partir de poucos graus de amplitude. A banda de amplitude de onda em que a Etapa A inercial começa a falhar é medida com muitos toques e vários estados de mar.

A escolha entre condutividade sozinha, profundidade sozinha, ou os dois, depende das respostas do grupo de prototipagem e do que já está no veículo.
