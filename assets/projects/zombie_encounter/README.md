# zombie_encounter

Demo autónomo: um soldado escolhe pickups na cidade, foge/dispara a zombies que
vê, e zombies (deitados ou a vaguear) perseguem-no e atacam. Toda a lógica de
jogo está em `Scripts/player.zen`, `Scripts/zombie.zen` e `Scripts/game.zen` -
este ficheiro é o passo a passo para montar a cena no editor.

## Correcções da revisão (segunda passagem)

Sete correcções pedidas depois da primeira entrega, cada uma verificada
contra o motor antes de aplicar:

1. **`player.zen`** - recolha de pickup por `goal_reached()` estava errada:
   ao voltar de FIGHTING (goal = posição própria) para COLLECTING, o goal
   antigo já lia "alcançado" e marcava o pickup como recolhido sem o
   jogador lá ter ido. Agora há uma flag `_goal_is_pickup`, só verdadeira
   logo a seguir a um `set_goal(pickup)`, e a recolha decide por
   **distância** (`pickup_radius`) - nunca por `goal_reached()`.
2. **`player.zen` e `zombie.zen`** - `look_at()` a cada frame enquanto o
   Agent também está a orientar o dono pela navegação
   (`Agent::pullAgentPose()`/`ownerMoved()`, `Agent.cpp:637-660`) resultava
   numa luta de rotação. Zombie: `_face()` saiu de CHASING (só existe em
   ATTACKING). Jogador: `_face()` só em FIGHTING (goal = posição própria).
   **Ressalva verificada depois de aplicar isto**: `pullAgentPose()`
   corre incondicionalmente sobre qualquer Agent `simulating()` -
   `Scene.cpp:528-576` mostra que corre sempre a seguir ao update dos
   componentes/scripts, não só quando o Agent está mesmo a mover-se - por
   isso mesmo em ATTACKING/FIGHTING o `_face()` ainda é sobreposto no
   frame seguinte pelo `mOrientation` (congelado, já não pela navegação
   activa). É uma melhoria real (o zombie já não gira a apontar para trás
   enquanto persegue), mas não é uma rotação 100% definitiva sem um
   `Agent.set_sync_rotation(false)` que a API não expõe - ver lacuna nº 7.
3. **`game.zen`** - zombies instanciados com `parent=self.node` herdavam a
   transform de "Game"; `set_position()` é local. Agora instanciam na raiz
   da cena (`parent=None`) e são colocados com `set_global_position()`.
   `zombie.zen` já usava posições globais em tudo (`origin`, wander goals) -
   confirmado, sem alteração necessária aí.
4. **`player.zen`** - novo `health`, `on_event` trata `"damage"`, estado
   DEAD (`stand_dead_2` uma vez, `Agent.set_active(False)`, rename com o
   prefixo `dead_`). **`zombie.zen`** - ATTACKING agora chama
   `player.send_event("damage", self.attack_damage)` no momento em que a
   animação de ataque arranca e a distância ainda está dentro de
   `attack_range`. `zombie.zen._find_player()` trata um jogador morto
   (nome com o prefixo `dead_`) como "não há jogador" e volta a WANDERING.
5. **`zombie.zen._die()`** - `self.agent.set_active(False)` (não só
   `set_goal` parado): `Agent::simulating()` (`Agent.cpp:604-608`) exige
   `active()`, e é isso que impede `pullAgentPose()` de continuar a
   escrever a rotação/posição do dono por cima do que o Ragdoll está a
   produzir.
6. **`zombie.zen`** ATTACKING usa agora `layer.play_one_shot(clip,
   "zombie idle", blend)` em vez de `PLAY_ONCE` simples - o layer volta
   sozinho ao idle em loop quando o ataque acaba
   (`Animation.cpp:194-198`, dentro do motor, nada a fazer no update do
   script) em vez de congelar no último frame do ataque.
7. Três notas novas no README (checklist e troubleshooting): física
   obrigatória para o raycast ver alguma coisa (na altura, só RigidBody -
   ver correcção seguinte para o que mudou desde então); não usar
   "Generate Animation (in place)" no `zombie_standup`
   (`FbxImporter.cpp:1256-1268`); um corpo com Ragdoll activo não tem
   `GameObject` dono, logo um raio que lhe acerte devolve
   `game_object = None` e a linha de vista já trata isso como bloqueado.

## Correcção do motor (terceira passagem)

Depois da segunda revisão, o motor mudou: `Scene::raycast()` passou a testar
também `Collider`s de shape Mesh, não só `RigidBody`s - a lacuna nº 6
apontada acima (e na secção de lacunas) foi o que motivou a correcção,
segundo o coordenador. Verificado por leitura antes de mexer no README
(`Scene.cpp:3411-3469`, `Collider.cpp:70-113`, `PhysicsEvents.h:41-48`,
`SceneScriptBindings.cpp:995-1010`) - **nenhum script mudou**, só a
checklist de autoria: a cidade já não precisa de caixas `RigidBody` a
aproximar as paredes, leva `Collider` shape Mesh directamente sobre a
malha real, desde que o objecto esteja `Static` (exigido por
`Collider::rebuildMeshFromRenderer()`, que se recusa a bakear de outra
forma). O soldado e o zombie continuam com `RigidBody` Kinematic+Capsule -
são móveis, e só RigidBody cobre esse caso. Ver o aviso reescrito na
secção (a), o passo 3 dessa secção, e a lacuna nº 6 (agora "resolvida
durante esta tarefa").

## Checklist de autoria no editor

### (a) Mapa

1. Importar `city.rmesh` para a cena como objecto `city` (usa o
   `city.material` que já vem ao lado no search path).
2. Marcar o objecto `city` **Static** (checkbox **"Static"** no inspector -
   `InspectorPanel.cpp:789`, chama `GameObject::setStatic(true)`).
   Obrigatório antes do passo seguinte - `Collider::rebuildMeshFromRenderer()`
   recusa-se a bakear num objecto não-Static (`Collider.cpp:89-95`, log:
   "needs GameObject::setStatic(true) before a Mesh shape can be baked").
3. Adicionar componente **Collider** ao objecto `city`, combo **Shape** =
   **Mesh** (é o "trimesh" - não há nome "trimesh" na UI; o Collider tem
   Sphere/Box/Capsule/Mesh, `Collider.h:17-22`, `InspectorPanel.cpp:4620`).
   Se o objecto ainda não estiver Static, o próprio painel do Collider
   mostra um botão **"Mark Static"** que faz os dois passos de uma vez
   (marca Static e já chama `rebuildMeshFromRenderer()`,
   `InspectorPanel.cpp:4692-4705`); já Static, usa **"Rebuild From
   MeshRenderer"** (`InspectorPanel.cpp:4714`) sempre que precisares de
   rebakear (malha trocada, por exemplo - a bake é feita uma vez em espaço
   de mundo e nunca se refaz sozinha).
4. Adicionar componente **NavMeshSurface** ao mesmo objecto (ou a um objecto
   pai que cubra o chão) e clicar **Bake** no inspector. Confirma
   `built() == true` antes de continuar - nada anda sem isto.

> **Aviso verificado sobre `Scene.raycast()`** (usado pelo tiro do jogador e
> pela linha de vista dos zombies): `Scene::raycast()` agora vê duas coisas
> (`Scene.cpp:3411-3469`) - (1) qualquer `RigidBody`, shape Sphere/Box/Capsule,
> e (2) qualquer `Collider` de shape **Mesh** cujo dono esteja `Static`
> (o mesh é bakeado em espaço de mundo uma vez, `Collider.cpp:89-95` -
> `mMeshColliderCount == 0` salta este segundo passo inteiro quando a cena
> não tem nenhum). Um `Collider` sozinho com shape Sphere/Box/Capsule
> **continua invisível** a este raycast - só Mesh conta, e só num objecto
> Static. É por isto que a cidade (estática, geometria complexa) leva
> Collider+Mesh, e o soldado/zombie (móveis) levam RigidBody+Capsule em vez
> disso - ver os dois casos abaixo. `hit.game_object` também já vem
> preenchido para um hit de Collider Mesh (antes só vinha de
> `hit.body->owner()`; agora `WorldRayHit::gameObject` é preenchido nos
> dois casos, `PhysicsEvents.h:41-48`) - um tiro que acerte na parede
> devolve o `GameObject` da parede, não `nil`.

### (b) Marcadores

4. Criar objectos vazios `pickup_0`, `pickup_1`, ..., `pickup_N` nos pontos
   onde o soldado deve recolher. O nome tem de ser exactamente este prefixo +
   índice sequencial a partir de 0 sem saltos (`player.zen`/`game.zen` param
   de procurar em `pickup_0` e avançam até ao primeiro `nil`).
5. Criar objectos vazios `spawn_0`, `spawn_1`, ..., `spawn_N` nos pontos onde
   os zombies devem nascer. Mesma regra de numeração sequencial.

### (c) Soldado (jogador)

6. Criar o objecto do soldado com `MeshRenderer` a apontar para
   `futuristic_soldier_anim.rmesh` (material `futuristic_soldier_anim.material`).
7. Adicionar `Animator`, bind ao `futuristic_soldier_anim.rskel`, e associar o
   `AnimationSet` que tenha os clips desta tabela (secção "Clips" abaixo).
8. Adicionar `Agent` (radius/senseRange ajustados ao corredor da cidade) e a
   behavior **NavMeshBehavior** no inspector (isto é uma AI::Behavior
   C++-only - adiciona-se pelo inspector, não por script; o script só faz
   `set_goal`/`goal_reached` sobre o Agent).
9. Criar um filho chamado exactamente `muzzle` na ponta da arma (posição de
   onde o raycast do tiro parte) - o script encontra-o com
   `find_child("muzzle", true)`.
10. Adicionar **RigidBody** ao soldado, combo **Body Type** = **Kinematic**
    (movido pelo Agent/NavMeshBehavior, não pela física), combo **Shape** =
    **Capsule**. Não uses Collider+Mesh aqui - o mesh só é bakeado num
    objecto marcado Static (`Collider.cpp:89-95`), e o soldado move-se;
    marcá-lo Static só para ganhar o Collider deixaria o resto do motor
    (culling estático, índices espaciais) a assumir que ele nunca mais
    muda de sítio. Um personagem só fica visível ao `Scene.raycast()` pelo
    lado RigidBody (ver aviso na secção (a)). Sem isto o zombie nunca
    acerta o jogador com o raycast de linha de vista.
11. Adicionar `ZenBehaviour` com `Scripts/player.zen`.
12. Dar nome exacto **"Player"** ao objecto do soldado - é por este nome que
    `zombie.zen` o encontra (`self.scene.find("Player")`).

### (d) Prefab do zombie

12. Criar um objecto temporário com `MeshRenderer` -> `model.rmesh`
    (`model.material`), escala **0.01** (Mixamo em cm, mesma convenção do
    demo antigo).
13. `Animator` com bind a `model.rskel` e o `AnimationSet` com os clips de
    zombie da tabela abaixo.
14. `Agent` + **NavMeshBehavior** (mesma nota do passo 8).
15. **RigidBody**, combo **Body Type** = **Kinematic**, combo **Shape** =
    **Capsule** (mesma razão do soldado - sem isto o tiro do jogador e a
    linha de vista de outro zombie passam através dele).
16. Componente **Ragdoll** (`Radion::Ragdoll`, `RagdollComponent.h`) - já
    confirmado com binding de script (`get_component(Ragdoll)`,
    `.activate()`) no final desta tarefa; ver secção "Lacunas da API" para o
    detalhe de quando isso ficou disponível.
17. `ZenBehaviour` com `Scripts/zombie.zen`.
18. Guardar este objecto como prefab em **`Scenes/zombie.rprefab`** (Save as
    Prefab no inspector). É este caminho exacto que `game.zen` usa em
    `zombie_prefab`. **Nota de correcção**: a extensão pedida na tarefa era
    `.prefab.json`, mas o editor grava prefabs como `.rprefab`
    (confirmado em `assets/projects/ruins/Scenes/firefly.rprefab`, formato
    interno `"radion-scene"`, ver `Prefab.h`) - usa `.rprefab`.
19. Apagar o objecto temporário da cena (o prefab já ficou gravado).

> **Aviso verificado sobre a importação do `zombie_standup`**: no menu de
> contexto do `.fbx` em Assets, **não uses "Generate Animation (in place)"**
> para este clip especificamente - usa "Generate Animation" normal (com root
> motion) ou aceita o deslocamento horizontal. O "in place" pina a altura
> vertical do clip inteiro à posição do **frame mais baixo** da raiz
> funcional (`FbxImporter.cpp:1256-1268`, comentado como "the LOWEST point of
> the root track" precisamente porque assume um ciclo de locomoção onde esse
> ponto é o contacto com o chão). Num clip de deitado-a-levantar o frame mais
> baixo É a pose deitada - pinar a essa altura faz o boneco flutuar durante
> todo o "stand up" em vez de ficar no chão a levantar-se.

### (e) Objecto Game

20. Criar um objecto vazio chamado **"Game"** e adicionar `ZenBehaviour` com
    `Scripts/game.zen`. Se o caminho do prefab (passo 18) não for
    `Scenes/zombie.rprefab`, ajusta a propriedade `zombie_prefab` no
    inspector deste componente.

### (f) O que verificar se algo não anda

- **Zombies não se movem**: NavMeshSurface não fez bake, ou o Agent não tem
  NavMeshBehavior no inspector - confirma os dois antes de mexer no script.
- **Zombie não levanta**: o clip `zombie_standup` tem de estar no
  AnimationSet do prefab com este nome interno exacto (ver tabela); ou o
  jogador nunca fica dentro de `sight_range` com linha de vista livre
  (raycast a bater em paredes antes do jogador).
- **Jogador não dispara**: falta o filho `muzzle`, ou nenhum zombie está
  dentro de `fire_range`/`sight_range` do jogador.
- **Zombie não morre**: `send_event`/`has_script` têm de existir no build do
  motor (ver secção de lacunas) - sem eles `damage` nunca chega a
  `on_event`.
- **Corpo não desmorona**: o binding de `Ragdoll` tem de estar exposto a
  scripts (ver lacuna principal abaixo); sem isso `get_component(Ragdoll)`
  devolve `nil` e `_die()` não chama `activate()`.
- **Nomes não batem certo**: `pickup_N`/`spawn_N`/`zombie_N` têm de ser
  sequenciais a partir de 0 sem saltos - os três scripts param de procurar no
  primeiro índice que não existe.
- **Tiro/linha de vista atravessam a cidade**: falta o `Collider` shape
  Mesh na `city` (e o objecto marcado Static - sem isso o bake nem corre) -
  ver aviso na secção (a).
- **Tiro/linha de vista atravessam o soldado ou um zombie**: falta o
  `RigidBody` (Kinematic + Capsule) nesse objecto - um Collider sozinho não
  chega para um personagem, só para o mesh estático da cidade. Ver aviso na
  secção (a).
- **Um zombie morto continua a "bloquear" a linha de vista de outro**: não é
  bug - um cadáver com Ragdoll activo já não é o `GameObject` do zombie, é um
  conjunto de `RigidBody` soltos das partes do Ragdoll
  (`Physics::Ragdoll::activate()`, `character/Ragdoll.h`) sem GameObject
  dono nenhum. Um raio que acerte num deles devolve
  `hit.game_object == None` - `_has_line_of_sight()` já trata isso como
  "bloqueado" (o mesmo caminho que uma parede), de propósito.

## Clips - nome do ficheiro -> nome interno gravado no `.ranim`

Verificado com `head -c 400 ficheiro.ranim | strings` (o campo depois de
`CLIP` é o nome que `animator.play()`/`layer.play()` têm de usar - **não** o
nome do ficheiro).

### Zombie (`radion-examples/assets/models/zombie/`)

| ficheiro                    | nome interno (usar em `.play()`) |
|------------------------------|-----------------------------------|
| `zombie_standup.ranim`       | `zombie_standup`                  |
| `zombie_walk.ranim`          | `zombie_walk`                     |
| `zombie_run.ranim`           | `zombie_run`                      |
| `zombie_attack.ranim`        | `zombie_attack`                   |
| `zombie biting.ranim`        | `zombie biting`                   |
| `zombie biting_2.ranim`      | `zombie biting_2`                 |
| `zombie_reaction_hit.ranim`  | `Zombie Reaction Hit` (maiúsculas e espaços, diferente do ficheiro - não usado pelos scripts actuais, mas fica registado) |
| `zombie scream.ranim`        | `zombie scream` (não usado pelos scripts actuais) |
| `zombie idle.ranim`          | `zombie idle` (não usado pelos scripts actuais) |

### Soldado (`radion-examples/assets/models/soldier/`)

O nome interno **larga o prefixo `futuristic_soldier_anim_`** do nome do
ficheiro - atenção a isto, é a diferença mais fácil de errar.

| ficheiro                                              | nome interno (usar em `.play()`) |
|---------------------------------------------------------|-------------------------------|
| `futuristic_soldier_anim_stand_idle_aim.ranim`          | `stand_idle_aim`              |
| `futuristic_soldier_anim_stand_run_forward_aim.ranim`   | `stand_run_forward_aim`       |
| `futuristic_soldier_anim_stand_fire_one_shot.ranim`     | `stand_fire_one_shot` (não usado pelos scripts actuais) |
| `futuristic_soldier_anim_stand_reload.ranim`            | `stand_reload` (não usado pelos scripts actuais) |
| `futuristic_soldier_anim_stand_dead_2.ranim`            | `stand_dead_2` (não usado pelos scripts actuais) |

`player.zen` só usa `stand_idle_aim` (a lutar) e `stand_run_forward_aim` (a
ir buscar o pickup) - os outros clips estão à disposição do autor da cena
para os estados que quiser acrescentar depois.

## Lacunas da API encontradas (verificadas por leitura, não por execução)

Nada abaixo foi "corrigido" - só usado como está ou contornado no script,
como pedido. Ordenado por impacto.

1. **`Radion::Ragdoll` - binding de script confirmado (chegou a meio deste
   trabalho).** `runtime/scene/include/RagdollComponent.h` existe (classe
   `Radion::Ragdoll`, `ComponentType::Ragdoll`) e, à data final deste
   relatório, `SceneScriptBindings.cpp` já regista a classe `"Ragdoll"`
   (linha 3215) com `activate()` (0), `deactivate()` (0), `is_active()` (0),
   `is_valid()` (0), `get_collision_mask()`/`set_collision_mask(mask)`. Isto
   chegou a meio desta tarefa (outro agente a editar `runtime/scene` em
   paralelo, como avisado) - `get_component(Ragdoll)` e
   `self.ragdoll.activate()` em `zombie.zen` já batem certo com esta API tal
   como está. Não havia binding nenhum quando comecei a escrever o script;
   fica registado para o caso de alguém ler este README antes do binding
   estar presente no binário em causa.
2. **`Vec3` sem `normal()`/`normalize()`/`cross()`.** A tarefa descrevia a
   API do `Vec3` como tendo `normal`/`cross`, mas `SceneScriptBindings.cpp`
   só regista `__init__`, `length`, `__add__`, `__sub__`, `__mul__` na
   classe `Vec3` (linhas 2113-2124). Os dois scripts tiveram de normalizar
   à mão (`v * (1.0 / v.length())`) em vez de chamar `.normal()` - função
   `_normalized(self, v)` em ambos. Um `cross()` real faria falta a
   qualquer script que precise de um eixo perpendicular (não foi preciso
   aqui, mas normal() vai fazer falta em quase todo o script de movimento
   futuro - vale a pena adicionar os dois no motor).
3. **Sem forma de encontrar objectos por tag ou por componente a partir de
   script.** `GameObject::setTag()` existe em C++
   (`runtime/scene/include/GameObject.h:64`) mas não está exposto
   (`goSetName`/`goGetName` existem, tag não). `Scene` só tem
   `find(name)` (scan linear, documentado como "never per frame" no
   próprio `Scene.h:100-102`) - sem `find_by_tag`/`find_all_with_component`,
   `player.zen` e `game.zen` só puderam identificar zombies e pickups por
   convenção de nome (`pickup_N`, `spawn_N`, `zombie_N`) e repetir
   `scene.find()` num ciclo a cada frame nalguns casos (mitigado com cache
   nos handles já resolvidos, mas a verificação de vivo/morto continua a
   chamar `is_disposed()`/`get_name()` por zombie por frame). Um
   `Scene.find_by_tag(tag)` ou equivalente eliminava toda esta convenção.
4. **Sem pausa da Scene por script.** Não há nenhum binding tipo
   `scene.set_paused()`/`Time.set_scale()`. `game.zen` trata KEY_SPACE só
   com um log, exactamente como a tarefa pediu para fazer quando a
   binding não existe - não inventei nenhuma.
5. **Sem reload de cena por script.** Não há `scene.load()`/`reload()`.
   KEY_R em `game.zen` faz o que dá para fazer com o que existe: destrói os
   zombies actuais, reactiva os pickups, e volta a instanciar os zombies
   nos spawn points - não é um restart completo da cena (câmara/estado do
   jogador não são repostos), mas é honesto sobre o que a API permite.
6. **Resolvido durante esta tarefa: `Scene.raycast()` não via Collider
   nenhum.** Na primeira entrega deste README, `Scene::raycast()` percorria
   só `mRigidBodies`, e como `RigidBody` não tem shape Mesh
   (`RigidBodyShape` é só Sphere/Box/Capsule, `RigidBody.h:61-66`), não
   havia forma de um raycast de jogo ver a malha da cidade com exactidão.
   Confirmado corrigido no motor no fim desta tarefa: `Scene::raycast()`
   agora também percorre `mColliders`, testa os de shape Mesh contra o seu
   `TriangleOctree`, e fica com o hit mais próximo entre as duas
   passagens (`Scene.cpp:3411-3469`); `WorldRayHit` ganhou o campo
   `gameObject`, preenchido nos dois casos (`PhysicsEvents.h:41-48`), e é
   dele que a bind `RaycastHit.game_object` já lê (`SceneScriptBindings.cpp:995-1010`).
   O que continua a ser verdade, e não é bug nenhum: um `Collider` de shape
   diferente de Mesh continua invisível a `Scene.raycast()` (só RigidBody
   cobre Sphere/Box/Capsule), e um Collider Mesh só é visto se o dono
   estiver `Static` - `Collider::rebuildMeshFromRenderer()` recusa-se a
   bakear de outra forma (`Collider.cpp:89-95`), porque o octree é bakeado
   uma vez, em espaço de mundo, e nunca se refaz sozinho. Geometria de
   malha que se move (não pode ser Static) continua sem forma de ficar
   visível a um raycast, exactamente como um personagem - por isso o
   soldado e o zombie continuam a usar RigidBody+Capsule, não Collider.
7. **`Agent.set_sync_rotation` não existe - `look_at()` em ATTACKING também
   é sobreposto, não só em CHASING.** Verificado ao aplicar a correcção 2:
   `Scene::update()` chama "Component update" (onde corre o `ZenBehaviour`,
   logo o `_face()` do script) **antes** de `updateAgents()`/
   `pullAgentPose()` (`Scene.cpp:528-576`), e `pullAgentPose()`
   (`Agent.cpp:649-660`) escreve `setGlobalRotation(mOrientation * ...)`
   **incondicionalmente** em todo o agente `simulating()` com
   `mSyncRotation` ligado - não há guarda nenhuma por velocidade ou por
   goal parado. `mSyncRotation` é `true` por omissão
   (`Agent.h:715`, `setSyncRotation()` existe em C++ mas não está exposto
   a scripts nem ao inspector - grep confirmado nos dois). Logo mesmo em
   ATTACKING (goal = posição própria, velocidade ~0) o `_face()` do
   zombie escrito num frame é reposto pelo `mOrientation` congelado no
   frame seguinte, todos os frames - só menos visível do que em CHASING
   porque `mOrientation` já não está a mudar activamente (a filtragem de
   `Agent::updateOrientation()` só actualiza acima de 0.1 de velocidade),
   mas continua a não ser o script a decidir a rotação final. Um
   `Agent.set_sync_rotation(bool)` exposto a scripts (ou no inspector)
   resolvia isto - sem ele, orientar um Agent por script nunca é
   definitivo enquanto o Agent estiver activo.

## Convenções escolhidas (para quem for montar a cena)

- **Nome do jogador**: exactamente `"Player"` (zombie.zen procura por este
  nome fixo, propriedade `player_name`).
- **Nomes dos zombies**: `game.zen` nomeia cada instância `zombie_0`,
  `zombie_1`, ... pela ordem dos `spawn_N` (propriedade
  `zombie_name_prefix`); `player.zen` procura pelos mesmos nomes.
- **Marca de morte**: `zombie.zen._die()` não desactiva o objecto (isso
  pararia o `Ragdoll.onUpdate()` - `Scene::update()` só chama componentes de
  objectos `isActiveInHierarchy()`, `Scene.cpp:533` - e o corpo congelava a
  meio da queda). Em vez disso, renomeia para `dead_<nome antigo>`
  (propriedade `dead_name_prefix`/`dead_zombie_name_prefix`, `"dead_"` por
  omissão nos três scripts). `player.zen` e `game.zen` tratam um zombie como
  morto quando o nome começa por este prefixo.
- **Caminho do prefab do zombie**: `Scenes/zombie.rprefab` (propriedade
  `zombie_prefab` em `game.zen`) - ver nota de correcção da extensão acima.
- **Pickup recolhido**: `player.zen` desactiva o objecto (`set_active(false)`)
  em vez de o destruir - um pickup não tem componente nenhum que precise de
  continuar activo, ao contrário do zombie morto.

## Métodos usados e onde estão registados

Todos verificados por leitura em
`runtime/scene/src/SceneScriptBindings.cpp` (linhas aproximadas) e
`runtime/script/src/ScriptModule.cpp`, `vendor/zenpy/libzen/src/builtin_math.cpp`.

- `GameObject.get_position/set_position` - 411/419
- `GameObject.get_global_position/set_global_position` - 573/581
- `GameObject.get_name/set_name` - 373/383
- `GameObject.get_active/set_active` - 393/402
- `GameObject.is_disposed` - 564
- `GameObject.find_child(name, recursive)` - 535 (arity 2)
- `GameObject.look_at(target, up)` - 650 (arity 2)
- `GameObject.get_component(Class)` - 778
- `GameObject.send_event(name, value)` - 888 (arity 2, devolve nº de scripts
  que trataram)
- `GameObject.has_script()` - 856
- `Scene.find(name)` - 905
- `Scene.raycast(origin, direction, max_distance, ignore)` - 993 (arity 4,
  `ignore` opcional)
- `Scene.instantiate(path, parent)` - 1028 (arity 2, `parent` opcional)
- `Vec3.__init__/length/__add__/__sub__/__mul__` - 2113-2124 (sem
  `normal()`/`cross()`, ver lacunas)
- `Agent.set_goal/get_goal/goal_reached/set_goal_radius/set_max_speed/
  set_desired_speed/set_radius/set_sense_range` - 1569-1683
- `Component.set_active(bool)` - 2171 (arity 1; usado em `zombie.zen._die()`
  e `player.zen._die()` sobre o `Agent`, para parar `Agent::simulating()`
  sem tocar no `GameObject`)
- `Ragdoll.activate()` - 2091 (arity 0, devolve bool; usado em
  `zombie.zen._die()`)
- `Animator.play(clip, mode, blend_time)` - 2821 (chama sempre `layer(0)`,
  `Animation.cpp:145-148`)
- `Animator.get_layer(index)` - 2849
- `AnimationLayer.play/set_paused/seek/is_finished/play_one_shot` -
  1054/1112/1527/1194/1080 (`play_one_shot`, arity 3, devolve sozinho ao
  `return_to` quando o Once acaba - `Animation.cpp:194-198`)
- `Input.is_key_down/is_key_pressed` - `ScriptModule.cpp:25/33`
- `math.random()/random(max)/random(min,max)`,
  `math.sin/cos` - `builtin_math.cpp:215,280,281`
- `str.starts_with(prefix)` - `vendor/zenpy/libzen/src/invoke_string.inl:217`
  (builtin de string, arity 1, devolve bool)

## Estado dos entregáveis marcados como "a confirmar" pela tarefa

- **`send_event`/`has_script`**: já existem no ficheiro de bindings lido
  (`goSendEvent`, linha 888; `goHasScript`, linha 856) - confirmados, não
  ficaram por confirmar.
- **Componente Ragdoll**: confirmado - existe em C++
  (`runtime/scene/include/RagdollComponent.h`) e ganhou binding de script
  (`SceneScriptBindings.cpp:3215`, classe `"Ragdoll"`, método `activate()`
  usado em `zombie.zen`) a meio desta tarefa, feito pelo outro agente em
  paralelo. `get_component(Ragdoll)` e `self.ragdoll.activate()` já batem
  certo com a API tal como ficou.
