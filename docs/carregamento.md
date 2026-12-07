# Carregamento das fases: onde vai o tempo e o que foi feito

Trabalho de 2026-12-04. Medido na máquina de 32 threads, build `RelWithDebInfo`. Tudo o que
acelera mora na engine e serve para qualquer jogo (medidor, cache em disco, pool de threads,
texturas assíncronas, cache dos níveis de detalhe, programas de céu compilados uma vez); o jogo só
chama e organiza a ordem das etapas.

## Resultado

Segundos do início do programa até "pronto" (`## start: ready in`), e do quadro 1 ao quadro 10.
"Antes" e "depois" são a mesma build, alternadas, duas amostras de cada; "antes" desliga o que tem
interruptor (`SE_TEXTURE_ASYNC=0,SE_CACHE=0,LOCO_LOAD_SERIAL=1`), mas ainda leva o que não tem: a
leitura do `.bin` do glTF de uma vez, os programas de céu compilados uma vez e a tabela DFG em
paralelo. "Frio" é sem nenhum cache (`-Cold`).

| Fase | pronto antes | pronto depois | pronto frio | quadros 1-10 antes | quadros 1-10 depois |
|---|---|---|---|---|---|
| test | 13,0 / 10,1 | 13,4 / 9,7 | 22,9 (luz assada: 13,7) | 4,7 / 5,1 | 1,1 / 0,8 |
| forest | 22,0 / 28,9 | 10,8 / 9,0 | 11,7 | 0,9 / 1,0 | 1,2 / 0,9 |
| islands | 9,2 / 11,6 | 9,5 / 8,7 | 10,8 | 2,0 / 2,3 | 0,7 / 0,7 |
| water | 8,5 / 7,9 | 7,6 / 8,1 | 8,1 | 1,2 / 1,0 | 0,7 / 0,7 |
| police | 11,9 / 7,8 | 8,0 / 8,2 | 8,2 | 2,6 / 2,2 | 0,6 / 0,6 |
| city | 14,5 / 10,7 | 10,5 / 10,7 | 10,2 | 8,9 / 7,2 | 1,0 / 1,0 |

Da saída do programa (uma volta inteira: carga, 1 s de jogo, fechamento), antes → depois:
test 19,2 / 16,5 → 15,8 / 11,9; forest 24,3 / 31,4 → 13,3 / 11,2; city 24,7 / 19,2 → 12,8 / 12,9.

Na medição do começo do dia, antes de qualquer mudança (máquina parada, quente): forest 20,95 s
até pronto e 22,2 s frio; islands 9,35; water 9,80; police 9,58; city 12,51 (e 22,4 s até a saída:
depois de pronto, os primeiros quadros calculavam os níveis de detalhe dos carros).

O que mudou, por fase:

- **forest**: de 21 a 29 s para 9 a 11 s até pronto. As plantas (`render: the plants`) caíram de
  11,3 s para 2,7 a 3,1 s quente e rodam junto com as animações; a leitura do glTF, de 3 s para
  0,36 s; `LodModel::Build` de 4,1 s para 0,4 s com cache.
- **city e test**: os primeiros quadros, de 7 a 9 s (city) e 5 s (test), para 1 s. Era o
  `MeshLod::Build` dos carros no primeiro uso; agora sai do cache em disco.
- **islands e police**: os primeiros quadros, de 2 a 2,6 s para 0,6 a 0,7 s.
- **water**: pouca diferença; o que sobra é a carga das animações.

## O que ainda custa

1. ~~Animações, 6,6 a 12 s em toda fase~~: resolvido em 2026-12-07 (ver "Animações"), 0,17 s
   com o cache, 1,9 s sem ele.
2. **Luz assada da fase de teste, fria: 13,7 s.** Só na primeira vez de cada build com fase,
   sol ou ajuste novos (`cache\light_*.bin`, do jogo).
3. **Floresta fria: plantas 7,7 s**, dos quais `MeshLod::Build` 2,5 s e `MeshLod::Thin` 2,5 s
   (nenhum cache ainda) e as imagens dos materiais em camadas 7 s em threads.
4. **Primeiro quadro, 0,4 a 0,8 s em toda fase.** Na fase de teste, cinco execuções seguidas:
   0,53 s do quadro 1 ao 2, dos quais 60 ms são os níveis de detalhe dos 300 carros lidos do
   cache e 70 ms os 30 programas de shader compilados no primeiro desenho; o resto não está
   atribuído (o driver na primeira vez de cada estado). Com a máquina ocupada, esse quadro já
   levou 2,1 s (o orçamento de 2 s para os quadros 1 a 10 estourou uma vez em quatro medições).

Próximos passos possíveis, nesta ordem: cache das imagens dos impostores (`Impostor::Bake`);
separar `LodModel` em preparar (threads) e enviar (GPU) para a floresta fria; o céu decodifica o
mesmo HDR duas vezes (`RenderWorld::SetupLighting` e `IBLProcessor`).

## Como medir

```powershell
.\scripts\load_times.ps1 -BuildDir C:\dev\_build\gta-loco-load -Stages
.\scripts\load_times.ps1 -Levels forest -Cold          # sem cache nenhum
.\scripts\load_times.ps1 -Budget                       # falha se uma fase passar do orçamento
.\scripts\load_times.ps1 -Levels test,forest -CacheCheck
```

Cada execução abre a fase, espera ficar pronta, joga 1 s (`LOCO_QUIT_AT=1`) e sai. O jogo
imprime:

- `## load: <etapa> <ms> <vezes>x`: tempo por etapa, da mais lenta para a mais rápida
  (`se::LoadProfile`, macro `SE_LOAD_SCOPE`). Etapas aninham; trabalho feito em várias threads
  soma mais que o tempo de relógio.
- `## start: ready in X s` e `## start: frame N at X s` para os 10 primeiros quadros; no
  quadro 10, `## load (first frames):` com o que ainda carregou depois do "pronto".
- `## load: cache: ...` e `## load: digest: ...` (ver "Teste do cache").

Os tempos oscilam: comparar sempre A/B alternado, duas amostras de cada. A carga das animações
sozinha varia de 6,6 s a 9,8 s entre execuções iguais.

Para medir "como era" na mesma build: `-Env 'SE_TEXTURE_ASYNC=0,SE_CACHE=0,LOCO_LOAD_SERIAL=1'`.

`-Cold` guarda a pasta `cache` como `cache.kept` e a devolve no fim. Antes ela era apagada a cada
execução e sobrava só a da última fase: a medição quente seguinte assava de novo a luz da fase de
teste (15 s) e estourava o orçamento.

Orçamentos (`-Budget`, em `load_times.ps1`): da partida à saída, cerca de 1,4 vez o medido quente
(test 17, forest 16, islands 15, water 15, police 17, city 19 s), e quadros 1 a 10 em menos de 2 s.

## Técnicas mantidas

| Técnica | Onde | Interruptor |
|---|---|---|
| Medidor de etapas `LoadProfile` | `engine/core/LoadProfile.*` | sempre |
| Cache em disco de dados derivados `DiskCache`: chave XXH64 da entrada + versão, cabeçalho de 64 bytes com checksum, leitura por mapeamento de memória, escrita em arquivo temporário + rename, arquivo corrompido rejeitado e apagado | `engine/core/DiskCache.*` | `SE_CACHE=0` (desliga), `SE_CACHE=refresh` (recalcula e regrava), `SE_CACHE_DIR` |
| Pool de threads de carga `LoadJobs()` (núcleos − 1) | `engine/core/Jobs.*` | |
| Texturas decodificadas nas threads de carga; ida para a GPU no primeiro uso ou em `Texture::FinishLoads()` | `engine/Renderer/Texture.cpp` | `SE_TEXTURE_ASYNC=0` |
| Níveis de detalhe (`MeshLod::Build` e `Thin`) no cache | `engine/Renderer/MeshLod.cpp` | `SE_CACHE=0` |
| Tabela DFG calculada por linhas em paralelo (200 ms → 15 ms) | `IBLProcessor::ComputeDfg` | |
| Programas dos cubemaps de céu e salas compilados uma vez por processo (48 compilações na fase de teste) | `IBLProcessor::CreateCubemapShader` | |
| Animações em thread própria enquanto a fase é montada | `Simulation::Init` | `LOCO_LOAD_SERIAL=1` |
| Animações importadas em todos os núcleos (arquivos lidos em paralelo, depois os clipes) | `AnimSet::ImportAll` | `LOCO_ANIM_THREADS=1` |
| Clipes importados no cache em disco (`anims`), chave pelo conteúdo dos arquivos e pelo código que importa | `src/anim/AnimSetCache.cpp` | `SE_CACHE=0` |
| Céu e plantas (com as ilhas) montados durante a carga das animações: só leem o que a fase já tem pronto quando avisa (`SimOptions::levelReady`) | `GameLayer::ContinueLoading`, `RenderWorld::BuildPlants`, `RenderWorld::kStepsBeforeSimulation` | `LOCO_LOAD_SERIAL=1` |
| `.bin` do glTF lido de uma vez (um caractere por vez levava 3 s para os 27 modelos da floresta) | `NatureRender.cpp` | |
| `glFinish` no fim de cada etapa: o trabalho de GPU da carga fica na tela de carga, não no primeiro quadro | `GameLayer::RunInitStep` | |

## Técnicas avaliadas e deixadas de lado

- **Cache de binário de programa (`glProgramBinary`)**: compilar e ligar todos os shaders da
  carga custa 4 a 23 ms com o cache do driver quente. Não compensa.
- **Texturas comprimidas offline (BC7/BC5/BC4) em cache**: a decodificação já roda inteira nas
  threads de carga, fora do caminho crítico; o envio para a GPU é 0,2 a 0,3 s na floresta. Fica
  para quando a memória de vídeo apertar, não pelo tempo de carga.

## Teste do cache

`DiskCache::Tally` soma o hash de todo resultado que passa pelo cache, lido ou calculado. A
mesma carga tem de dar o mesmo digest com cache e sem cache. `load_times.ps1 -CacheCheck` roda
cada fase quatro vezes: `SE_CACHE=0`, pasta do cache apagada, quente, e com cada arquivo do
cache estragado (um byte trocado no meio). Resultado em 2026-12-04:

```
test     off      digest caf8fbb3a708cae0 of  300 results; 0 read, 300 missed, 0 rejected, 0 written
test     gone     digest caf8fbb3a708cae0 of  300 results; 204 read, 96 missed, 0 rejected, 96 written
test     warm     digest caf8fbb3a708cae0 of  300 results; 300 read, 0 missed, 0 rejected, 0 written
test     spoiled  digest caf8fbb3a708cae0 of  300 results; 204 read, 96 missed, 96 rejected, 96 written (96 spoiled)
forest   off      digest 7c93671902246754 of   98 results; 0 read, 98 missed, 0 rejected, 0 written
forest   gone     digest 7c93671902246754 of   98 results; 0 read, 98 missed, 0 rejected, 98 written
forest   warm     digest 7c93671902246754 of   98 results; 98 read, 0 missed, 0 rejected, 0 written
forest   spoiled  digest 7c93671902246754 of   98 results; 0 read, 98 missed, 98 rejected, 98 written (98 spoiled)
```

(Na fase de teste, 300 níveis de detalhe dos carros para 96 malhas diferentes: as repetidas já
saem do cache na primeira execução.)

Testes de unidade: `loco_tests run load_` (hash, cache: erros de leitura, versão, modo,
`FileHash`, `Prune`; `MeshLod` com cache igual ao sem cache) e `loco_tests textures` (contexto
GL oculto: pixels na GPU iguais ao arquivo, 40 de uma vez, textura largada antes do envio,
movida durante a carga, ligação de textura preservada, arquivo inexistente, de texto ou
cortado, recorte `CreateCutout` igual a `CreateCutoutFromPixels` em todos os níveis). Rodar
também com `SE_TEXTURE_ASYNC=0`. Em 2026-12-04: 53 e 30 verificações, nenhuma falha, nos dois
modos.

## Animações (2026-12-07)

Medido na fase de teste, com os arquivos de animação no cache do sistema (`loco_lab`, 1 s de jogo):

| Caso | animações (waited for) | pronto em |
|---|---|---|
| antes: uma thread, sem cache (`LOCO_ANIM_THREADS=1,SE_CACHE=0`) | 12,00 s | 15,16 s |
| todos os núcleos, sem cache (`SE_CACHE=0`) | 1,62 s | 5,17 s |
| cache frio (pasta `anims` apagada: importa, calcula os hashes e grava) | 1,94 s | 5,91 s |
| cache quente | 0,17 s | 4,26 a 4,37 s |

Para onde iam os 12 s: `anim: files parsed (assimp)` 8,3 s (443 arquivos FBX e glTF, 650 MB),
`anim: takes baked onto the skeleton` 3,5 a 3,7 s (497 takes), `anim: hinges measured and
cleaned` 0,07 s. Os quatro casos dão o mesmo digest das animações (`## start:   animations: 467
clips ..., digest 1e892dce62f169f2`) e o mesmo digest da carga no quadro 10.

Como funciona:

- **Em paralelo** (`AnimSet::ImportAll`): primeiro todos os arquivos lidos pelo assimp, os maiores
  antes; depois os clipes, com os que leem um arquivo em comum na mesma thread e na ordem do
  conjunto (o importador guarda a pose de referência de cada take, e ela sai igual à de uma
  importação em série). O mapa dessas poses ganhou um mutex.
- **Cache** (`AnimSetCache.cpp`, tipo `anims` do `DiskCache`, 94 MB para o `novo.json`): a chave
  é o hash do conteúdo dos arquivos do conjunto e de cada arquivo que um clipe lê, do esqueleto
  (ossos, mapa humanoide, pele), da versão do assimp e de `LOCO_ANIM_CODE_HASH`, o SHA-256 dos
  fontes da importação (`cmake/anim_code_hash.cmake`, refeito pelo build quando um deles muda;
  lista em `LOCO_ANIM_CODE` no `CMakeLists.txt`). Mexer no importador importa de novo, sem
  versão para lembrar de subir.
- **Hashes dos arquivos** (tipo `animstamp`): ler 650 MB a cada partida custaria 0,25 s, então o
  hash de cada arquivo fica guardado com tamanho e data; só arquivo com tamanho ou data novos é
  lido de novo. Arquivo tocado mas igual dá o mesmo hash: os clipes ainda saem do cache.
- A pasta guarda os três conjuntos mais novos (outro conjunto, outra build) e apaga temporários
  de gravações interrompidas com mais de uma hora.
- `AnimFile::Open` guardava cada arquivo lido pelo caminho até o fim do processo: um clipe salvo
  de novo com o jogo aberto era reimportado da leitura velha, e o cache gravaria esse clipe velho
  sob a chave do arquivo novo. Agora um arquivo com tamanho ou data diferentes é lido de novo.
- Campo novo em `Clip`, `ClipImportReport` ou `HingeAxes`: o `static_assert` de tamanho em
  `AnimSetCache.cpp` falha até o campo entrar na lista de campos gravados.

Testes: `loco_tests run load_anims` (conjunto pequeno: cache igual ao sem cache campo a campo,
arquivo tocado lido, arquivo trocado e conjunto mudado importados de novo, cache estragado
rejeitado, uma thread igual a várias) e `load_anims_full` (o conjunto do jogo como o jogo recebeu,
contra importado de novo sem cache em várias threads e em uma).

## Chave do cache dos níveis de detalhe

A chave leva a versão do meshoptimizer e `kCacheVersion` (em `MeshLod.cpp`). Quem mudar o que
`BuildUncached` ou `ThinUncached` produz para a mesma entrada sobe `kCacheVersion`. A primeira
versão usava a data de compilação do arquivo: qualquer cabeçalho mexido recompilava
`MeshLod.cpp` e jogava o cache fora a cada build.

## Ordem da carga

1. Janela e renderizador.
2. `Simulation::Init`: modelo do personagem; animações numa thread própria; a fase é montada ao
   mesmo tempo; `levelReady` avisa o `GameLayer`.
3. Enquanto as animações carregam, o `GameLayer` faz as etapas 0 e 1 de `RenderWorld` (céu,
   plantas e ilhas), uma por quadro da tela de carga.
4. Animações prontas: física, pessoas, carros, bordas escaláveis.
5. Etapas 2 a 4: luz assada, a fase, pessoas, objetos e carros.

As etapas que rodam cedo só podem ler da fase o que fica fixo depois de `levelReady`: plantas,
cobertura do chão, ilhas, sol, zonas e o ponto de partida do jogador. As caixas não: as marcas
das bordas escaláveis entram no fim de `Init`.
