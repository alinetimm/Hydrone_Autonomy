# Arquitetura de detecção de toque na água por fusão

Projeto Hydrone (FINEP/FURG). Documento de projeto que reencaminha o detector de pouso em água de detecção pura por IMU para fusão com sensor físico de contato. Base de evidência em `docs/teste_inicial/RELATORIO_FUNCIONAMENTO.md` e nas figuras F1, F4b e F5 do Teste Inicial.

## O que o Teste Inicial provou

A detecção inercial não é fonte segura de toque na água. O detector foi posto à prova em quatro transições de meio reais, todas da mesma campanha, todas descidas suaves com pequenos baques de instabilidade antes do corte de motor, que é o modo operacional do Hydrone. O resultado é um acerto, duas não-detecções e um falso positivo com o veículo ainda no ar. Isso não é conjectura, é medição.

O ponto mais grave é o falso positivo no ar. Num dos quatro pousos (`log_37_c2`) o detector disparou 0.98 s antes do toque, com o motor em rampa ativa de correção subindo para 0.596, ou seja, o veículo ainda lutando pela estabilidade no ar, não assentado. Num sistema de malha fechada esse disparo desarma o veículo a metros da água. Um detector que perde toques é insuficiente. Um detector que dispara no ar é perigoso, e um único desarme no ar já é inaceitável.

A causa está no modo de pouso. A descida suave com instabilidade antes do corte produz um trem de baques de aceleração parecidos, e o toque na água é um deles, não necessariamente o maior. O detector de impacto é, no fundo, um detector do maior solavanco, então quando o maior solavanco é um baque da instabilidade e não o toque, ele erra, ora perdendo o toque, ora disparando no baque anterior.

O sinal também é imprevisível. O limiar de detecção calibrado no próprio ruído de voo varia mais de nove vezes entre pousos da mesma campanha, mesmo dia, mesma água. A razão sinal-ruído dos quatro pousos forma um contínuo que atravessa a fronteira de detecção, sem um discriminante que separe de antemão os pousos que o detector vai pegar dos que vai perder. Não há onde colocar um limiar que funcione, os casos se sobrepõem. Um limiar adaptativo, testado de forma causal e também na versão que olha o futuro inteiro, não recupera o caso ruim, o que mostra que a não separabilidade é intrínseca à feature nesse regime, não um problema de calibração.

O único acerto aparente extra era artefato. A "separação" do `log_37_c2` dependia inteiramente de uma janela de ruído específica que excluía o próprio segundo do disparo. Com a janela natural, o limiar empata com o pico em razão sinal-ruído exatamente 1.0 e a detecção some. Não havia folga de sinal, havia escolha de método.

## Consequência de projeto

O sensor físico de contato é requisito de segurança, não melhoria de cobertura. A diferença importa para a decisão de compra. Uma melhoria de cobertura se adia, um item de segurança não. O que o Teste Inicial mostrou é que a detecção inercial pode comandar desarme com o veículo no ar, e a única forma de eliminar essa classe de erro é uma medida que não dependa da amplitude do impacto. O contato com a água é presença, não amplitude, então não dispara no ar por definição, não tem o problema de razão sinal-ruído, e não é enganado pelo trem de baques da instabilidade.

O detector inercial não é descartado, muda de papel. De fonte primária passa a redundância para toque com energia, útil em pouso firme ou emergência, nunca sozinho na decisão de desarme. O `land_detector.py` congelado permanece intacto e vira uma das entradas do nó de fusão, não a decisão.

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

O sensor de contato entrou como item de segurança, e por isso tem prioridade sobre outras integrações. A justificativa para aprovar a compra não é melhorar a taxa de detecção, é remover a possibilidade de o veículo desarmar no ar. O Teste Inicial registrou esse erro em campo, num dos quatro pousos, comprovado pelo sinal de motor. Enquanto a decisão de desarme depender só do IMU, esse risco existe. O sensor de contato o elimina.

Estas decisões têm prazo, porque o sensor precisa estar no veículo antes da fase de água controlada, e sensor tem compra, vedação, integração e leitura.

Qual sensor de condutividade ou molhamento cabe no ponto mais baixo do casco do Hydrone J, com eletrodos que resistam a água salgada e doce.

O sensor de profundidade da fase ArduSub já está especificado, e onde ele fica montado, para saber se ele confirma imersão progredindo ou só profundidade maior.

Como cada sensor é lido, por GPIO ou ADC do Pixhawk, por companion computer, ou por microcontrolador auxiliar publicando em ROS 2.

Qual o prazo de compra e integração de cada um, para saber se cabe antes do marco de setembro.

## Decisões em aberto

O critério exato de assentamento seguro, banda de atitude e `T_settle`, sai do passo offline no `log_37_c2` e é confirmado na água controlada.

A não confiabilidade da detecção inercial na água apoia-se em uma sessão de dois ciclos mais as simulações sintéticas de energia e estado de mar. A água controlada confirma com hipóteses diretas, o limiar de detecção varia entre pousos, e o detector dispara falso com onda a partir de poucos graus de amplitude. A banda de amplitude de onda em que a Etapa A inercial começa a falhar é medida com muitos toques e vários estados de mar.

A escolha entre condutividade sozinha, profundidade sozinha, ou os dois, depende das respostas do grupo de prototipagem e do que já está no veículo.
