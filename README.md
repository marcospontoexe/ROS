# ROS 1 Noetic: anotações de estudo

Estas são as minhas anotações sobre o ROS 1, distribuição Noetic, feitas durante os cursos [ROS Basics in 5 Days](https://app.theconstruct.ai/courses/55) e [ROS Navigation in 5 Days](https://app.theconstruct.ai/courses/57), da plataforma The Construct. O guia explica pacotes, launch files, tópicos, serviços, ações, ferramentas de depuração e navegação autônoma com a Navigation Stack, e cada assunto aponta para um pacote de exemplo deste repositório. Ele foi escrito para quem já usa o terminal do Linux e sabe o básico de Python, mas está começando no ROS.

> O ROS Noetic, última versão do ROS 1, chegou ao fim do suporte em 31 de maio de 2025 ([anúncio oficial](https://discourse.openrobotics.org/t/ros-noetic-end-of-life-may-31-2025/43160)). Os pacotes continuam disponíveis para instalação, mas não recebem mais correções. As minhas anotações de ROS 2 estão no repositório [ROS_2](https://github.com/marcospontoexe/ROS_2).

## Índice

- [Organização do repositório](#organização-do-repositório)
- [Instalação do ROS Noetic](#instalação-do-ros-noetic)
  - [Como verificar a instalação](#como-verificar-a-instalação)
  - [Criar um workspace catkin](#criar-um-workspace-catkin)
  - [Rodar um pacote de exemplo](#rodar-um-pacote-de-exemplo)
- [Conceitos básicos](#conceitos-básicos)
  - [Pacotes](#pacotes)
  - [Launch files](#launch-files)
  - [Criar um pacote](#criar-um-pacote)
  - [Compilar um pacote](#compilar-um-pacote)
  - [Nós](#nós)
  - [Servidor de parâmetros](#servidor-de-parâmetros)
  - [roscore](#roscore)
  - [Variáveis de ambiente](#variáveis-de-ambiente)
- [Como os nós se comunicam](#como-os-nós-se-comunicam)
- [Tópicos](#tópicos)
  - [Comandos para tópicos](#comandos-para-tópicos)
  - [Mensagens](#mensagens)
  - [Criar um tipo de mensagem](#criar-um-tipo-de-mensagem)
  - [Publishers](#publishers)
  - [Subscribers](#subscribers)
  - [Quiz de tópicos](#quiz-de-tópicos)
- [Serviços](#serviços)
  - [Comandos para serviços](#comandos-para-serviços)
  - [Exemplos de serviços](#exemplos-de-serviços)
  - [Mensagens de serviço](#mensagens-de-serviço)
  - [Criar uma mensagem de serviço](#criar-uma-mensagem-de-serviço)
  - [Usar uma classe Python num servidor de serviço](#usar-uma-classe-python-num-servidor-de-serviço)
- [Ações](#ações)
  - [Mensagens de ação](#mensagens-de-ação)
  - [Chamar uma ação](#chamar-uma-ação)
  - [Acompanhar a ação sem bloquear o programa](#acompanhar-a-ação-sem-bloquear-o-programa)
  - [Cancelar um goal](#cancelar-um-goal)
  - [Comunicação entre cliente e servidor de ação](#comunicação-entre-cliente-e-servidor-de-ação)
  - [axclient](#axclient)
  - [Servidor de ação](#servidor-de-ação)
  - [Criar uma mensagem de ação](#criar-uma-mensagem-de-ação)
- [Ferramentas de depuração](#ferramentas-de-depuração)
  - [Logs](#logs)
  - [rqt_console](#rqt_console)
  - [rqt_plot](#rqt_plot)
  - [rqt_graph](#rqt_graph)
  - [rosbag](#rosbag)
  - [RViz](#rviz)
- [Navegação](#navegação)
  - [Mapeamento](#mapeamento)
  - [Localização](#localização)
  - [Planejamento de trajetória](#planejamento-de-trajetória)
  - [Navigation Stack e move_base](#navigation-stack-e-move_base)
  - [Planejador global](#planejador-global)
  - [Planejador local](#planejador-local)
  - [Costmaps](#costmaps)
  - [Comportamentos de recuperação](#comportamentos-de-recuperação)
  - [Configuração do robô](#configuração-do-robô)
  - [Transformações entre frames](#transformações-entre-frames)
  - [Requisitos de hardware](#requisitos-de-hardware)

## Organização do repositório

| Pasta | O que tem |
| --- | --- |
| [Pacotes/exemplos/](Pacotes/exemplos/) | 31 pacotes criados nos exercícios dos cursos. Cada seção deste guia aponta para o pacote que mostra o assunto funcionando, e a seção [Rodar um pacote de exemplo](#rodar-um-pacote-de-exemplo) explica como executá-los. A pasta `catkin_ws/` tem um workspace inteiro, com o pacote `my_package`. |
| [projeto ROS Basics in 5 Days/](projeto%20ROS%20Basics%20in%205%20Days/) | Projeto de certificação do primeiro curso: um robô que segue paredes usando um tópico, um serviço e uma ação. O enunciado está no [leiame.md](projeto%20ROS%20Basics%20in%205%20Days/leiame.md). |
| [projeto ROS Navigation in 5 Days/](projeto%20ROS%20Navigation%20in%205%20Days/) | Projeto de certificação do segundo curso: mapeamento, localização e planejamento de trajetória com um TurtleBot3. O enunciado está no [Leia me.md](projeto%20ROS%20Navigation%20in%205%20Days/Leia%20me.md). A subpasta `pacotes de referencia/` tem outra versão dos mesmos três pacotes. |
| [Rtab/](Rtab/) | O texto do curso *RTAB-Map in ROS 101*, em inglês, num arquivo Word. |
| [imagens/](imagens/) | As figuras usadas neste guia. |

## Instalação do ROS Noetic

O Noetic roda no Ubuntu 20.04 (Focal). Os passos abaixo instalam o ROS a partir do repositório oficial `packages.ros.org`.

1. Cadastre o repositório do ROS no apt. O comando cria o arquivo `/etc/apt/sources.list.d/ros-latest.list`, que diz ao apt onde buscar os pacotes:

   ```bash
   sudo sh -c 'echo "deb http://packages.ros.org/ros/ubuntu $(lsb_release -sc) main" > /etc/apt/sources.list.d/ros-latest.list'
   ```

2. Adicione a chave do repositório. O apt usa essa chave para confirmar que os pacotes vêm mesmo do ROS:

   ```bash
   wget http://packages.ros.org/ros.key -O - | sudo apt-key add -
   ```

   A forma de instalar essa chave já mudou algumas vezes, e o `apt-key` está obsoleto nas versões mais novas do Ubuntu. Se o passo 3 der erro de chave (`NO_PUBKEY` ou chave expirada), use o passo de chaves da [página oficial de instalação do Noetic](https://wiki.ros.org/noetic/Installation/Ubuntu), que é atualizada quando a chave muda.

3. Atualize a lista de pacotes. O comando deve terminar sem erros e listar endereços de `packages.ros.org`:

   ```bash
   sudo apt-get update
   ```

4. Instale a versão completa para desktop, que traz o ROS, as ferramentas gráficas (RViz e rqt) e o simulador Gazebo:

   ```bash
   sudo apt-get install ros-noetic-desktop-full
   ```

   Outros pacotes seguem o padrão `ros-noetic-<nome do pacote>`. Para a parte de navegação deste guia, por exemplo, instale o gmapping e a Navigation Stack (que traz o `amcl`, o `map_server` e o `move_base`):

   ```bash
   sudo apt-get install ros-noetic-slam-gmapping ros-noetic-navigation
   ```

5. Carregue as variáveis de ambiente do ROS. Sem isso, o terminal não encontra os comandos `roscore`, `rosrun` e os demais. O primeiro comando vale só para o terminal atual; o segundo grava a linha no `.bashrc`, para que todo terminal novo já abra com o ROS carregado.

   ```bash
   source /opt/ros/noetic/setup.bash
   echo "source /opt/ros/noetic/setup.bash" >> ~/.bashrc
   ```

   Se houver mais de uma distribuição do ROS instalada, é esse `source` que decide qual delas o terminal usa.

6. Instale as ferramentas usadas para baixar dependências e montar workspaces:

   ```bash
   sudo apt install python3-rosdep python3-rosinstall python3-rosinstall-generator python3-wstool build-essential
   ```

7. Inicialize o `rosdep`, que instala as dependências de sistema dos pacotes e é exigido por alguns componentes do ROS:

   ```bash
   sudo rosdep init
   rosdep update
   ```

### Como verificar a instalação

1. Abra um terminal e rode `roscore`. Ele deve mostrar, entre outras linhas, `started core service [/rosout]` e ficar rodando.
2. Em outro terminal, rode `roscd`. O terminal deve ir para a pasta `/opt/ros/noetic`.

### Criar um workspace catkin

Os pacotes que você cria ficam num workspace catkin, uma pasta com uma estrutura que o ROS sabe compilar. Por convenção, ela se chama `catkin_ws` (de *catkin workspace*).

1. Crie a pasta do workspace com a subpasta `src`, onde ficam os pacotes:

   ```bash
   mkdir -p ~/catkin_ws/src
   ```

2. Compile o workspace vazio:

   ```bash
   cd ~/catkin_ws
   catkin_make
   ```

   O `catkin_make` cria as pastas `build` e `devel` e o arquivo `src/CMakeLists.txt`. Dentro de `devel` ficam vários arquivos `setup.*sh`.

3. Carregue o workspace no terminal. Isso põe os pacotes dele por cima dos pacotes do ROS instalados em `/opt/ros/noetic`:

   ```bash
   source devel/setup.bash
   ```

4. Confira a variável `ROS_PACKAGE_PATH`, que lista as pastas onde o ROS procura pacotes:

   ```bash
   echo $ROS_PACKAGE_PATH
   ```

   A saída deve começar pela pasta `src` do seu workspace, por exemplo `/home/<seu usuário>/catkin_ws/src:/opt/ros/noetic/share`. Se você tiver outros workspaces carregados, eles também aparecem na lista.

O `source devel/setup.bash` vale só para o terminal em que foi rodado. Repita-o em cada terminal novo, ou acrescente a linha ao `.bashrc`, como no passo 5 da instalação.

### Rodar um pacote de exemplo

Boa parte dos exemplos controla robôs das simulações do curso: o BB-8, o Kobuki, o TurtleBot, o Husky, um drone (pacote `ardrone_as`) e o braço robótico `iri_wam`. Essas simulações já vêm prontas no ambiente da The Construct. Fora dele, instale a simulação correspondente ou troque os nomes de tópicos e serviços pelos do seu robô.

Com o ROS instalado e o workspace `~/catkin_ws` criado, os passos abaixo rodam o pacote `my_package`, que não depende de simulação nenhuma.

1. Na raiz deste repositório, copie o pacote para a pasta `src` do workspace:

   ```bash
   cp -r Pacotes/exemplos/catkin_ws/src/my_package ~/catkin_ws/src/
   ```

2. Dê permissão de execução aos scripts Python. Eles estão guardados no repositório sem essa permissão, e o ROS só executa arquivos que a têm.

   ```bash
   chmod +x ~/catkin_ws/src/my_package/src/*.py
   ```

3. Os scripts começam com `#! /usr/bin/env python`, e não `python3`. No Ubuntu 20.04, o comando `python` só existe depois de instalar o pacote `python-is-python3`:

   ```bash
   sudo apt install python-is-python3
   ```

4. Compile o pacote e carregue o ambiente do workspace:

   ```bash
   cd ~/catkin_ws
   catkin_make --only-pkg-with-deps my_package
   source devel/setup.bash
   ```

5. Rode a launch file do pacote:

   ```bash
   roslaunch my_package my_package_launch_file.launch
   ```

   O terminal deve mostrar a frase `Help me Obi-Wan Kenobi, you're my only hope` duas vezes por segundo, até você apertar Ctrl+C.

Para os outros pacotes, troque `my_package` pelo nome do pacote e confira o nome das pastas dos scripts (alguns usam `scripts/`, outros `src/` ou `script/`).

## Conceitos básicos

O ROS (Robot Operating System) é um conjunto de ferramentas, bibliotecas e convenções para escrever software de robôs. Apesar do nome, não é um sistema operacional: ele roda sobre o Linux e cuida da troca de mensagens entre programas, do acesso ao hardware e da visualização de dados. Um sistema ROS é formado por vários programas pequenos, os nós, que conversam entre si.

O trabalho com um pacote segue sempre o mesmo ciclo:

```mermaid
flowchart LR
    A["Criar o pacote<br/>(catkin_create_pkg)"] --> B["Escrever os nós<br/>e as launch files"]
    B --> C["Compilar<br/>(catkin_make)"]
    C --> D["Carregar o ambiente<br/>(source devel/setup.bash)"]
    D --> E["Executar<br/>(roslaunch ou rosrun)"]
    E -- "mudou o código" --> C
```

Leia da esquerda para a direita: você cria o pacote uma vez, escreve o código, compila, carrega o ambiente e executa. Quando muda o código, volta à compilação. As seções a seguir explicam cada etapa.

### Pacotes

O ROS organiza os programas em pacotes. Um pacote reúne tudo o que um programa ROS precisa: código em Python ou C++, arquivos de configuração, de compilação, de parâmetros e as launch files. A estrutura básica é esta:

- `launch/`: as launch files.
- `src/`: o código-fonte (Python ou C++).
- `CMakeLists.txt`: as regras de compilação do CMake.
- `package.xml`: as informações do pacote e as dependências dele.

Para ir até a pasta de um pacote, use `roscd <nome_do_pacote>`.

### Launch files

Um programa ROS costuma ser iniciado por uma launch file, um arquivo XML com extensão `.launch` guardado dentro do pacote. O comando é `roslaunch <nome_do_pacote> <launch_file>`, em que `<nome_do_pacote>` é o pacote que contém a launch file e `<launch_file>` é o nome do arquivo.

Veja uma launch file que inicia o teleoperador de teclado do TurtleBot:

```xml
<launch>
  <!-- turtlebot_teleop_key already has its own built in velocity smoother -->
  <node pkg="turtlebot_teleop" type="turtlebot_teleop_key.py" name="turtlebot_teleop_keyboard"  output="screen">
    <param name="scale_linear" value="0.5" type="double"/>
    <param name="scale_angular" value="1.5" type="double"/>
    <remap from="turtlebot_teleop_keyboard/cmd_vel" to="/cmd_vel"/>   <!-- cmd_vel_mux/input/teleop"/-->
  </node>
</launch>
```

Todo o conteúdo fica dentro da tag `launch`. Cada tag `node` inicia um nó e tem estes atributos:

- `pkg`: o pacote que contém o programa.
- `type`: o arquivo do programa a executar, por exemplo um script Python.
- `name`: o nome que o nó terá no ROS.
- `output`: para onde vai a saída do programa (`screen` mostra no terminal).

Dentro de `node` podem aparecer outras tags:

- `param` grava um parâmetro no [servidor de parâmetros](#servidor-de-parâmetros), de onde o nó o lê. Assim dá para mudar o comportamento do nó sem mexer no código.
- `remap` troca o nome de um tópico. No exemplo, o nó publicaria em `turtlebot_teleop_keyboard/cmd_vel`, mas queremos que publique em `/cmd_vel`, então a tag faz o redirecionamento.

### Criar um pacote

Pacotes são criados dentro da pasta `src` de um workspace catkin (veja [Criar um workspace catkin](#criar-um-workspace-catkin)).

1. Vá para a pasta `src` do workspace:

   ```bash
   cd ~/catkin_ws/src
   ```

   Outra forma de chegar lá é digitar `roscd`, que leva a `catkin_ws/devel` quando o workspace está carregado, depois `cd ..` e `cd src`.

2. Crie o pacote. O primeiro argumento é o nome do pacote e os seguintes são os pacotes ROS de que ele depende:

   ```bash
   catkin_create_pkg my_package rospy std_msgs
   ```

   O comando cria a pasta `my_package` com a subpasta `src`, o `CMakeLists.txt` e o `package.xml`. Se você já copiou o `my_package` deste repositório na seção [Rodar um pacote de exemplo](#rodar-um-pacote-de-exemplo), apague a cópia antes (`rm -r ~/catkin_ws/src/my_package`) ou dê outro nome ao pacote novo.

3. Confira se o ROS encontra o pacote:

   ```bash
   rospack list | grep my_package
   roscd my_package
   ```

   O primeiro comando deve listar o pacote, e o segundo deve levar você até a pasta dele. Se o ROS não encontrar um pacote recém-criado, atualize a lista de pacotes com `rospack profile`.

4. Coloque o script Python, por exemplo `simple.py`, na pasta `src` do pacote. A primeira linha do script deve ser `#! /usr/bin/env python`, que diz ao sistema qual interpretador usar, e o script precisa importar a biblioteca `rospy`. Dê permissão de execução ao arquivo com `chmod +x`. No Ubuntu 20.04, esse `python` da primeira linha exige o pacote `python-is-python3` (veja o passo 3 de [Rodar um pacote de exemplo](#rodar-um-pacote-de-exemplo)).

5. Crie a pasta `launch` no pacote e, dentro dela, a launch file `my_package_launch_file.launch`. Use o formato da seção [Launch files](#launch-files), com uma tag `node` em que `pkg="my_package"` e `type="simple.py"`.

6. Compile o pacote, carregue o ambiente e execute o programa. A seção seguinte, [Compilar um pacote](#compilar-um-pacote), explica o `catkin_make` e o `source`.

   ```bash
   cd ~/catkin_ws
   catkin_make
   source devel/setup.bash
   roslaunch my_package my_package_launch_file.launch
   ```

O pacote [Pacotes/exemplos/catkin_ws/src/my_package](Pacotes/exemplos/catkin_ws/src/my_package) segue exatamente esses passos. Os outros pacotes criados nos cursos estão em [Pacotes/exemplos](Pacotes/exemplos).

### Compilar um pacote

Depois de criar ou alterar um pacote, compile o workspace com `catkin_make`. O comando compila tudo o que está em `src` e só funciona se for rodado na raiz do workspace:

```bash
cd ~/catkin_ws
catkin_make
```

Em seguida, carregue o workspace com `source devel/setup.bash`. Sem isso, o ROS não enxerga as mudanças que você acabou de compilar.

Em projetos grandes, compilar tudo demora. Para compilar só um pacote e as dependências dele, use:

```bash
catkin_make --only-pkg-with-deps <nome_do_pacote>
```

### Nós

Os nós são os programas do ROS. Comandos úteis:

- `rosnode list` mostra os nós em execução.
- `rosnode info <nome_do_nó>` mostra os detalhes de um nó, como os tópicos que ele publica e assina.
- `rosrun <nome_do_pacote> <nome_do_executável>` executa um nó sem precisar de launch file nem do caminho completo do arquivo. Dá para passar parâmetros na mesma linha: em `rosrun turtlesim turtle_teleop_key _param:=value`, o trecho `_param:=value` define o parâmetro `param` desse nó.

### Servidor de parâmetros

O servidor de parâmetros é um dicionário em que o ROS guarda parâmetros. Os nós leem esses valores durante a execução, e eles costumam guardar dados fixos, como configurações.

- `rosparam list` lista os parâmetros.
- `rosparam get <nome_do_parâmetro>` mostra o valor de um parâmetro.
- `rosparam set <nome_do_parâmetro> <valor>` muda o valor de um parâmetro.

### roscore

O `roscore` é o processo principal do ROS: ele registra os nós e permite que eles se encontrem. Nada funciona sem um `roscore` rodando, e o comando para iniciá-lo é simplesmente `roscore`. O `roslaunch` inicia um `roscore` sozinho se não houver nenhum rodando; o `rosrun`, não.

![Diagrama do roscore](imagens/roscore.jpg)

### Variáveis de ambiente

O ROS depende de algumas variáveis de ambiente do Linux. Para ver todas, rode `export | grep ROS`. As mais importantes são:

- `ROS_MASTER_URI`: o endereço onde o `roscore` está rodando. Normalmente é o próprio computador (`localhost`).
- `ROS_PACKAGE_PATH`: as pastas do disco onde o ROS procura pacotes.

## Como os nós se comunicam

Os nós trocam mensagens de três formas: tópicos, serviços e ações. O diagrama mostra quem envia o quê em cada uma.

```mermaid
flowchart LR
    subgraph T["Tópico"]
        P[Publisher] -- mensagem --> S[Subscriber]
    end
    subgraph SV["Serviço"]
        C[Cliente] -- Request --> SS[Servidor]
        SS -- Response --> C
    end
    subgraph A["Ação"]
        CA[Cliente de ação] -- goal --> SA[Servidor de ação]
        SA -- "feedback (várias vezes)" --> CA
        SA -- result --> CA
    end
```

Cada caixa é um tipo de comunicação. No tópico, a mensagem vai num só sentido, do publisher para quem estiver ouvindo. No serviço, o cliente faz um pedido (Request) e recebe uma resposta (Response). Na ação, o cliente envia um objetivo (goal), recebe notícias do andamento (feedback) enquanto a tarefa roda e, no fim, o resultado (result).

A tabela resume quando usar cada uma, com base nas seções a seguir:

| | Tópico | Serviço | Ação |
| --- | --- | --- | --- |
| Tipo de troca | Fluxo contínuo de mensagens | Pedido e resposta | Pedido, acompanhamento e resposta |
| Quem chama fica esperando? | Não | Sim, até a resposta chegar | Não, pode fazer outras coisas enquanto isso |
| Partes da mensagem | 1 | 2: Request e Response | 3: goal, result e feedback |
| Exemplo deste guia | Leituras do laser | Mover o robô por um tempo e parar | Tirar fotos durante 10 segundos |

## Tópicos

Um tópico é um canal com nome em que os nós publicam e leem mensagens. É por tópicos que você manda o robô se mover e lê os sensores dele, e as [ações](#ações) também são construídas sobre tópicos.

### Comandos para tópicos

- `rostopic list` lista os tópicos disponíveis.
- `rostopic echo /nome_do_tópico` mostra as mensagens publicadas no tópico, uma atrás da outra.
- `rostopic echo /nome_do_tópico -n1` mostra só a próxima mensagem publicada.
- `rostopic info /nome_do_tópico` mostra o tipo de mensagem do tópico (`Type`), os nós que publicam nele (`Publishers`) e os nós que o assinam (`Subscribers`).
- `rostopic -h` lista todas as opções do `rostopic`.

### Mensagens

Os tópicos transportam mensagens, e cada tópico tem um tipo de mensagem. O ROS já traz muitos tipos prontos, e vale usá-los sempre que possível em vez de criar um novo. A figura mostra alguns pacotes de mensagens padrão:

![Tipos de mensagens padrão do ROS](imagens/tipo%20de%20mensagens.png)

Cada tipo de mensagem é definido num arquivo `.msg`, guardado na pasta `msg` de um pacote. Para ver os campos de um tipo, use `rosmsg show <tipo_da_mensagem>`.

### Criar um tipo de mensagem

Quando nenhuma mensagem pronta serve, você pode criar a sua. O exemplo desta seção cria a mensagem `Age`, que guarda uma idade em anos, meses e dias. São seis passos:

1. Criar a pasta `msg` dentro do pacote.
2. Criar o arquivo da mensagem.
3. Editar o `CMakeLists.txt`.
4. Editar o `package.xml`.
5. Compilar.
6. Usar a mensagem no código.

**Cuidado com o nome do script.** Se o script Python que importa a mensagem tiver o mesmo nome do pacote, a importação falha com um erro dizendo que não encontra `msg`. Num pacote `my_package`, por exemplo, um script `my_package.py` faz o Python procurar a mensagem dentro do próprio script em vez do pacote. Dê ao script um nome diferente do pacote.

**Passo 2: o arquivo `.msg`.** Dentro da pasta `msg`, crie o arquivo `Age.msg` com um campo por linha, no formato `tipo nome`:

```text
float32 years
float32 months
float32 days
```

**Passo 3: o `CMakeLists.txt`.** Edite quatro funções. Quase todo o `CMakeLists.txt` gerado pelo `catkin_create_pkg` vem comentado, inclusive estas funções; em vez de colar o texto abaixo, procure cada função no arquivo, tire o comentário e complete o que falta.

1. `find_package()` lista os pacotes necessários para compilar mensagens de tópicos, serviços e ações. No `package.xml`, eles entram como `build_depend`.

   ```cmake
   find_package(catkin REQUIRED COMPONENTS
     rospy
     std_msgs
     message_generation   # acrescente message_generation depois dos outros pacotes
   )
   ```

2. `add_message_files()` lista as mensagens do pacote (as da pasta `msg`) que serão compiladas.

   ```cmake
   add_message_files(
     FILES
     Age.msg
   )
   ```

3. `generate_messages()` importa os pacotes usados na compilação das mensagens.

   ```cmake
   generate_messages(
     DEPENDENCIES
     std_msgs
   )
   ```

4. `catkin_package()` lista os pacotes de que precisa quem for executar algo do seu pacote. Todos eles devem estar no `package.xml` como `exec_depend`.

   ```cmake
   catkin_package(
     CATKIN_DEPENDS rospy message_runtime
   )
   ```

**Passo 4: o `package.xml`.** Acrescente estas três linhas dentro da tag `package`:

```xml
<build_depend>message_generation</build_depend>
<build_export_depend>message_runtime</build_export_depend>
<exec_depend>message_runtime</exec_depend>
```

**Passo 5: compilar.** Na raiz do workspace, compile o pacote e carregue o ambiente:

```bash
roscd; cd ..
catkin_make --only-pkg-with-deps <nome_do_pacote>
source devel/setup.bash
```

O `source` carrega, entre outras coisas, as mensagens que o `catkin_make` acabou de gerar. Rode-o em todo terminal em que for usar a mensagem; sem ele, o Python dá erro de importação dizendo que não encontra a mensagem.

Para confirmar que a mensagem foi criada, rode `rosmsg show Age`. Se aparecerem os três campos, ela está pronta para uso.

**Passo 6: usar a mensagem.** No pacote [message](Pacotes/exemplos/message), o arquivo `msg/Age.msg` define essa mensagem, e o nó `publish_age_node`, do script `publish_age.py`, a importa e a publica no tópico `/age_info`.

### Publishers

Um publisher envia mensagens para um tópico. Pelo terminal, você publica uma mensagem com `rostopic pub <tópico> <tipo_da_mensagem> <valor>`, por exemplo:

```bash
rostopic pub /counter std_msgs/Int32 5
```

Exemplos:

- [my_publisher_example_pkg](Pacotes/exemplos/my_publisher_example_pkg): o nó `topic_publisher` publica no tópico `/counter` uma mensagem `Int32` duas vezes por segundo, somando 1 ao valor a cada vez.
- [my_publisher_move_pkg](Pacotes/exemplos/my_publisher_move_pkg): o nó `move_robot_node` publica uma mensagem `Twist` no tópico `/cmd_vel` para fazer o robô andar em círculo.

### Subscribers

Um subscriber lê as mensagens de um tópico.

- [my_subscriber_example_pkg](Pacotes/exemplos/my_subscriber_example_pkg): o nó `topic_subscriber` recebe as mensagens `Int32` do tópico `/counter`.
- [my_subscriber_odometry_pkg](Pacotes/exemplos/my_subscriber_odometry_pkg): o nó `odometry_node` recebe as mensagens `Odometry` do tópico `/odom`.

### Quiz de tópicos

O pacote [topics_quiz](Pacotes/exemplos/topics_quiz) resolve o quiz do módulo 5 do curso [ROS Basics in 5 Days](https://app.theconstruct.ai/courses/55), que pede um nó para guiar o robô sem bater nas paredes:

1. Um publisher escreve no tópico `/cmd_vel` para mover o robô.
2. Um subscriber lê o tópico `/kobuki/laser/scan`, onde o laser publica os dados dele.
3. Conforme as leituras do laser, o nó muda a velocidade enviada para `/cmd_vel` para desviar da parede.

A lógica pedida é esta:

1. Se a leitura do laser à frente do robô for maior que 1 metro, o robô segue em frente.
2. Se a leitura à frente for menor que 1 metro, o robô vira à esquerda.
3. Se a leitura do lado direito for menor que 1 metro, o robô vira à esquerda.
4. Se a leitura do lado esquerdo for menor que 1 metro, o robô vira à direita.

## Serviços

Um serviço oferece uma função do robô para qualquer nó chamar, por exemplo "mover o robô por alguns segundos e parar". Ele tem dois lados:

- O **servidor de serviço** oferece a função e devolve uma resposta (Response).
- O **cliente de serviço** chama a função enviando um pedido (Request).

O servidor precisa estar rodando antes de alguém chamar o serviço.

### Comandos para serviços

- `rosservice list` lista os serviços ativos.
- `rosservice info /nome_do_serviço` mostra quatro informações:
  - `Node`: o nó que oferece o serviço.
  - `URI`: o endereço onde o serviço pode ser acessado.
  - `Type`: o tipo de mensagem do serviço, no formato `pacote/NomeDoArquivo`, como nos tópicos.
  - `Args`: os argumentos que o serviço aceita quando é chamado.
- `rosservice call /nome_do_serviço` chama o serviço pelo terminal, o que ajuda muito nos testes. Depois do nome do serviço, aperte Tab duas vezes: o terminal completa a mensagem com os campos vazios (por exemplo `traj_name: ''`), e você preenche os valores entre as aspas.

### Exemplos de serviços

- [my_service_client_example_pkg](Pacotes/exemplos/my_service_client_example_pkg): um cliente que envia um Request ao serviço `/trajectory_by_name`. O servidor precisa estar rodando antes; inicie-o com `roslaunch trajectory_by_name start_service.launch`.
- [move_arm](Pacotes/exemplos/move_arm): a launch file `my_robot_arm_demo.launch` inclui a `start_service.launch` do pacote `iri_wam_reproduce_trajectory`, que inicia o servidor do serviço `/execute_trajectory`. Depois ela roda o cliente `moveArm.py`, que envia um Request do tipo `ExecTraj` com o arquivo de trajetória que o braço do robô deve seguir.
- [my_service_server_example_pkg](Pacotes/exemplos/my_service_server_example_pkg): um servidor de serviço chamado `/my_service`, que recebe um Request do tipo `Empty` e devolve um `EmptyResponse`. Para chamá-lo, rode `rosservice call /my_service "{}"` em outro terminal.
- [move_around_server_pkg](Pacotes/exemplos/move_around_server_pkg): a launch file `start_bb8_move_in_circle_service_server.launch` inicia o servidor do serviço `/move_bb8_in_circle`, que recebe uma mensagem vazia e faz o robô andar em círculo publicando uma mensagem `Twist` em `/cmd_vel`. A launch file `call_bb8_move_in_circle_service_server.launch` inicia o cliente que chama esse serviço; rode-a depois que o servidor estiver no ar.

### Mensagens de serviço

As mensagens de serviço ficam em arquivos `.srv`, na pasta `srv` do pacote. Para ver a estrutura de uma delas, use `rossrv show <pacote>/<NomeDaMensagem>`. O nome da mensagem aparece no campo `Type` do `rosservice info`. A figura mostra os dois comandos aplicados ao serviço `/trajectory_by_name`:

![Saída de rosservice info e rossrv show](imagens/mensagem%20de%20um%20servi%C3%A7o.png)

Uma mensagem de serviço tem duas partes, separadas por `---`:

- O **Request**, acima da linha, com os dados que o cliente precisa enviar para o servidor fazer o trabalho. Na figura, é a string `traj_name`.
- O **Response**, abaixo da linha, com o que o servidor devolve quando termina. Na figura, é o booleano `success` e a string `status_message`.

Ao compilar uma mensagem de serviço `TrajByName.srv`, o ROS gera três classes Python:

1. `TrajByName`, a própria mensagem, usada para abrir a conexão com o servidor:

   ```python
   traj_by_name_service = rospy.ServiceProxy('/trajectory_by_name', TrajByName)
   ```

2. `TrajByNameRequest`, usada pelo cliente para montar o pedido. O trecho abaixo vem do cliente do pacote [my_service_client_example_pkg](Pacotes/exemplos/my_service_client_example_pkg):

   ```python
   # Cria um objeto do tipo TrajByNameRequest
   traj_by_name_object = TrajByNameRequest()
   # Preenche o campo traj_name com o nome da trajetória
   traj_by_name_object.traj_name = "release_food"
   # Envia o pedido pela conexão e guarda a resposta
   result = traj_by_name_service(traj_by_name_object)
   ```

3. `TrajByNameResponse`, usada pelo servidor para devolver a resposta ao cliente quando o serviço termina.

### Criar uma mensagem de serviço

Uma mensagem de serviço pode ter quantos campos você precisar, de qualquer tipo que o ROS aceite.

1. Crie a pasta `srv` dentro do pacote e, nela, o arquivo `MyCustomServiceMessage.srv`.
2. Escreva os campos do Request acima de `---` e os do Response abaixo:

   ```text
   int32 duration    # tempo, em segundos, que o BB-8 vai passar andando em círculo
   ---
   bool success      # deu certo?
   ```

3. Edite o `CMakeLists.txt`.
4. Edite o `package.xml`.
5. Compile.

**O `CMakeLists.txt`.** São as mesmas quatro funções da mensagem de tópico, com `add_service_files()` no lugar de `add_message_files()`:

1. `find_package()` só localiza os pacotes necessários para compilar as mensagens; ele não os importa para a compilação. Os mesmos pacotes entram no `package.xml` como `build_depend`.

   ```cmake
   find_package(catkin REQUIRED COMPONENTS
     std_msgs
     message_generation
   )
   ```

2. `add_service_files()` lista as mensagens de serviço do pacote (as da pasta `srv`).

   ```cmake
   add_service_files(
     FILES
     MyCustomServiceMessage.srv
   )
   ```

3. `generate_messages()` importa os pacotes usados na compilação das mensagens de serviço.

   ```cmake
   generate_messages(
     DEPENDENCIES
     std_msgs
   )
   ```

4. `catkin_package()` lista os pacotes de que precisa quem for executar algo do seu pacote. Todos devem estar no `package.xml` como `exec_depend`.

   ```cmake
   catkin_package(
     CATKIN_DEPENDS rospy
   )
   ```

Com as quatro funções editadas, o arquivo fica parecido com este:

```cmake
cmake_minimum_required(VERSION 2.8.3)
project(my_custom_srv_msg_pkg)

## Pacotes necessários para COMPILAR as mensagens de tópicos, serviços e ações.
## Aqui eles só são localizados, para que as funções seguintes os encontrem.
## No package.xml, declare-os como build_depend.
find_package(catkin REQUIRED COMPONENTS
  std_msgs
  message_generation
)

## Mensagens de serviço da pasta srv que serão compiladas.
add_service_files(
  FILES
  MyCustomServiceMessage.srv
)

## Pacotes usados na compilação das mensagens.
generate_messages(
  DEPENDENCIES
  std_msgs
)

## Pacotes de que precisa quem executar algo deste pacote.
## Todos devem estar no package.xml como exec_depend.
catkin_package(
  CATKIN_DEPENDS rospy
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)
```

**O `package.xml`.** Os pacotes necessários para compilar as mensagens entram como `build_depend`; os necessários para executar os programas do pacote entram como `exec_depend`. Neste caso, basta acrescentar três linhas:

```xml
<build_depend>message_generation</build_depend>
<build_export_depend>message_runtime</build_export_depend>
<exec_depend>message_runtime</exec_depend>
```

**Compilar.** Rode `catkin_make --only-pkg-with-deps <nome_do_pacote>` na raiz do workspace e depois `source devel/setup.bash`. Para confirmar que a nova mensagem existe, rode `rossrv list | grep MyCustomServiceMessage`.

O pacote [services_quiz](Pacotes/exemplos/services_quiz) usa uma mensagem desse tipo, a `BB8CustomServiceMessage.srv`. O Request tem dois campos, `float64 side` (o tamanho do lado do quadrado) e `int32 repetitions` (quantas vezes repetir o quadrado), e o Response tem um, `bool success`. A launch file `start_bb8_move_custom_service_server.launch` inicia o servidor `bb8_move_custom_service_server.py`, que oferece o serviço `/move_bb8_in_square_custom`. A launch file `call_bb8_move_in_square_custom_service_server.launch` inicia o cliente `bb8_move_custom_service_client.py`, que envia o Request e faz o robô andar em quadrado.

### Usar uma classe Python num servidor de serviço

Um servidor de serviço pode usar uma classe definida em outro arquivo. No pacote [poo](Pacotes/exemplos/poo), a classe `MoveBB8`, do arquivo `bb8_move_circle_class.py`, faz o robô BB-8 andar em círculo. O servidor `bb8_move_circle_service_server.py` importa essa classe e oferece o serviço `/move_bb8_in_circle`, que usa a mensagem `ServiceMessage.srv` (Request `int32 duration`, Response `bool success`). Quando alguém chama o serviço, o servidor cria um objeto `MoveBB8` e faz o robô andar em círculo pelo tempo recebido no campo `duration` do Request.

```python
#! /usr/bin/env python

import rospy
from std_srvs.srv import Empty, EmptyResponse
from poo.srv import ServiceMessage, ServiceMessageResponse   
from bb8_move_circle_class import MoveBB8

def my_callback(request):
    rospy.loginfo("The Service move_bb8_in_circle has been called")
    movebb8_object = MoveBB8()
    movebb8_object.move_bb8(request.duration)
    rospy.loginfo("Finished service move_bb8_in_circle")
    response = ServiceMessageResponse()
    response.success = True
    return response

rospy.init_node('service_move_bb8_in_circle_server') 
my_service = rospy.Service('/move_bb8_in_circle', ServiceMessage , my_callback)
rospy.loginfo("Service /move_bb8_in_circle Ready")
rospy.spin() # keep the service open.
```

Para testar, rode `rosservice call /move_bb8_in_circle`, aperte Tab duas vezes e preencha o campo `duration`. Para saber mais sobre orientação a objetos em Python, veja o meu repositório [POO (Object-Oriented Programming) no Python](https://github.com/marcospontoexe/Python/blob/main/README.md).

## Ações

Uma ação, como um serviço, oferece uma função do robô para outros nós chamarem. A diferença é que quem chama um serviço fica parado até ele terminar, enquanto quem chama uma ação pode continuar fazendo outras coisas durante a execução. Além disso, a ação manda notícias do andamento, o feedback, enquanto roda.

- O nó que oferece a função tem um **servidor de ação**.
- O nó que chama a função tem um **cliente de ação**, que se conecta ao servidor de ação do outro nó.

Para descobrir as ações disponíveis num robô, rode `rostopic list`. Cada servidor de ação aparece como cinco tópicos com o mesmo prefixo, terminados em `cancel`, `feedback`, `goal`, `result` e `status`. São esses os tópicos usados para conversar com o servidor de ação.

### Mensagens de ação

Chamar uma ação é enviar uma mensagem ao servidor de ação, e a mensagem de ação tem três partes:

- **goal**: o pedido, com o que o servidor deve fazer.
- **result**: o que o servidor devolve quando termina.
- **feedback**: as notícias que o servidor manda de tempos em tempos enquanto trabalha. Como chamar uma ação não trava o programa de quem chamou, é pelo feedback que ele acompanha o andamento.

Cada parte pode ter mais de um campo. A figura mostra a mensagem de ação de um drone que tira fotos:

![Mensagem de ação com goal, result e feedback](imagens/mensagens%20action.png)

- O goal tem o campo `nseconds`, do tipo `int32`: por quantos segundos o drone deve tirar fotos. Como `int32` é um tipo básico do ROS, não é preciso dizer de qual pacote ele vem.
- O result tem o campo `allPictures`, uma lista (`[]`) de mensagens `CompressedImage` do pacote `sensor_msgs`, com todas as fotos tiradas.
- O feedback tem o campo `lastImage`, uma única `CompressedImage`, com a última foto tirada.

As mensagens de ação ficam na pasta `action` do pacote, em arquivos `.action`. Para um arquivo chamado `Ardrone.action`, o código Python usa o tipo `ArdroneAction` para a ação e `ArdroneGoal()` para montar o goal.

### Chamar uma ação

O pacote [my_action_client_example_pkg](Pacotes/exemplos/my_action_client_example_pkg) tem um cliente de ação que chama o servidor `/ardrone_action_server` e faz o drone tirar fotos por 10 segundos. Antes de rodar o cliente, deixe o servidor rodando com `roslaunch ardrone_as action_server.launch`.

### Acompanhar a ação sem bloquear o programa

O cliente de ação em Python é um objeto `SimpleActionClient`, que tem duas funções para saber se a ação terminou e como:

1. `wait_for_result()` espera a ação terminar e então retorna `True`. Enquanto espera, o programa fica parado, então ela não serve quando você quer fazer outras coisas ao mesmo tempo.
2. `get_state()` retorna na hora um número inteiro com o estado da ação:

   ```text
   0 ==> PENDING
   1 ==> ACTIVE
   2 ==> PREEMPTED
   3 ==> SUCCEEDED
   4 ==> ABORTED
   5 ==> REJECTED
   6 ==> PREEMPTING
   7 ==> RECALLING
   8 ==> RECALLED
   9 ==> LOST
   ```

Com `get_state()`, você escreve um laço `while` que confere o estado a cada volta (ainda rodando, terminou com sucesso, foi abortada...) e faz outras tarefas enquanto a ação não termina.

Exemplos (todos precisam do servidor rodando, com `roslaunch ardrone_as action_server.launch`):

- [my_action_client_getstate_pkg](Pacotes/exemplos/my_action_client_getstate_pkg) tem dois nós. O `example_with_waitforresult_action_client_node` espera a ação terminar antes de seguir; o `example_no_waitforresult_action_client_node` continua trabalhando enquanto a ação roda.
- [client_action_move_drone_around_pkg](Pacotes/exemplos/client_action_move_drone_around_pkg) chama o servidor de ação para tirar fotos e, enquanto as fotos são tiradas, faz o drone andar em círculo. Quando sai a última foto, isto é, quando o servidor de ação termina, o drone para. O movimento é feito num laço que envia os comandos de velocidade e, a cada volta, confere com `get_state()` se a ação acabou.

### Cancelar um goal

Dá para cancelar um goal antes de o servidor de ação terminá-lo. Em inglês, isso se chama *preempting a goal*. O cliente cancela com:

```python
client.cancel_goal()
```

No pacote [cancel_action_pkg](Pacotes/exemplos/cancel_action_pkg), o programa envia um goal, espera duas voltas do laço e cancela. O servidor encerra o goal, e `get_state()` passa a retornar 2, que na tabela acima é `PREEMPTED`. O código do exemplo chama esse valor de `DONE`, nome que vem da classe `SimpleGoalState` do actionlib.

O ROS tem um problema conhecido com ações: quando a conexão cai, o servidor mostra o aviso abaixo. Isso costuma acontecer ao cancelar um goal ou ao encerrar um programa que tenha um cliente de ação, e o aviso não afeta o funcionamento.

```text
[WARN] Inbound TCP/IP connection failed: connection from sender
terminated before handshake header received. 0 bytes were received.
Please check sender for additional details.
```

### Comunicação entre cliente e servidor de ação

Cada parte da mensagem de ação (goal, result e feedback) trafega num tópico próprio. A figura mostra os cinco tópicos entre o cliente de ação (à esquerda) e o servidor de ação (à direita). As setas indicam quem publica: o cliente publica em `goal` e `cancel`; o servidor publica em `status`, `result` e `feedback`.

![Tópicos entre o cliente e o servidor de ação](imagens/action%20comunications.png)

Quando um cliente chama um servidor de ação, acontece o seguinte:

1. O cliente envia o goal ao servidor pelo tópico `/<nome_do_servidor>/goal`.
2. Enquanto executa o goal, o servidor envia o feedback ao cliente pelo tópico `/<nome_do_servidor>/feedback`.
3. Quando termina, o servidor envia o result ao cliente pelo tópico `/<nome_do_servidor>/result`.

Como tudo passa por tópicos, você também pode chamar um servidor de ação publicando direto no tópico `goal`, imitando o que o cliente em Python faz.

### axclient

Além de publicar no tópico `goal` ou enviar o goal por código Python, há um terceiro jeito, mais rápido: o `axclient`, uma interface gráfica do pacote `actionlib_tools` para enviar goals a um servidor de ação e ver o feedback e o result. Para abri-lo:

```bash
rosrun actionlib_tools axclient.py /<nome_do_servidor_de_ação>
```

### Servidor de ação

- [my_action_server_example_pkg](Pacotes/exemplos/my_action_server_example_pkg) cria o servidor de ação `fibonacci_as`, que usa a mensagem `FibonacciAction`. A função `goal_callback` é chamada a cada goal recebido. Para enviar um goal, use `rostopic pub /fibonacci_as/goal actionlib_tutorials/FibonacciActionGoal` seguido de Tab duas vezes, ou o axclient: `rosrun actionlib_tools axclient.py /fibonacci_as`.
- [action_server_drone_square_pkg](Pacotes/exemplos/action_server_drone_square_pkg) cria o servidor de ação `move_drone_square_as`, que faz o drone desenhar um quadrado. O goal diz por quanto tempo o drone anda em linha reta em cada lado; o feedback publica o número do lado em que o drone está; o result publica quantos segundos ele levou para fechar o quadrado.

### Criar uma mensagem de ação

Antes de criar uma mensagem de ação, veja se uma das que o ROS já traz serve:

- No pacote `actionlib`: `Test.action`, `TestRequest.action` e `TwoInts.action`.
- No pacote `actionlib_tutorials`: `Fibonacci.action` e `Averaging.action`.

Se nenhuma servir, crie a sua:

1. Crie a pasta `action` dentro do pacote.
2. Crie nela um arquivo `.action` com as três partes, nesta ordem, separadas por três hífens:

   ```text
   #goal
   pacote_da_mensagem/tipo_da_mensagem nome_do_campo_do_goal
   ---
   #result
   pacote_da_mensagem/tipo_da_mensagem nome_do_campo_do_result
   ---
   #feedback
   pacote_da_mensagem/tipo_da_mensagem nome_do_campo_do_feedback
   ```

   Se você não precisar de uma das partes (por exemplo, do feedback), deixe-a vazia, mas mantenha os separadores `---`.

3. Edite o `CMakeLists.txt`.
4. Edite o `package.xml`.
5. Compile.

**O `CMakeLists.txt`.** São quatro funções: `find_package()`, `add_action_files()`, `generate_messages()` e `catkin_package()`.

1. `find_package()` lista os pacotes necessários para compilar as mensagens. No `package.xml`, eles entram como `build_depend`. Mensagens de ação sempre precisam do `actionlib_msgs`.

   ```cmake
   find_package(catkin REQUIRED COMPONENTS
     std_msgs
     # seus outros pacotes entram aqui
     actionlib_msgs
   )
   ```

2. `add_action_files()` lista, abaixo de `FILES`, as mensagens de ação da pasta `action` que serão compiladas.

   ```cmake
   add_action_files(
     FILES
     Name.action
   )
   ```

3. `generate_messages()` importa os pacotes usados na compilação das mensagens de ação. Repita os pacotes do `find_package()`.

   ```cmake
   generate_messages(
     DEPENDENCIES
     std_msgs
     # seus outros pacotes entram aqui
     actionlib_msgs
   )
   ```

4. `catkin_package()` lista os pacotes de que precisa quem for executar algo do seu pacote. Todos devem estar no `package.xml` como `exec_depend`.

   ```cmake
   catkin_package(
     CATKIN_DEPENDS
     rospy
     # as dependências de execução do seu pacote entram aqui
   )
   ```

**O `package.xml`.**

1. Mensagens de ação sempre precisam do `actionlib_msgs` como dependência de compilação:

   ```xml
   <build_depend>actionlib_msgs</build_depend>
   ```

2. Se algum campo do `.action` usa uma mensagem de fora do `std_msgs`, como `nav_msgs/Odometry`, acrescente o pacote dela como dependência de compilação:

   ```xml
   <build_depend>nav_msgs</build_depend>
   ```

3. Os pacotes de que os programas do seu pacote precisam para rodar entram como dependência de execução. Não esqueça o `actionlib` e, em Python, o `rospy`:

   ```xml
   <build_export_depend>nav_msgs</build_export_depend>
   <exec_depend>nav_msgs</exec_depend>

   <build_export_depend>actionlib</build_export_depend>
   <exec_depend>actionlib</exec_depend>

   <build_export_depend>rospy</build_export_depend>
   <exec_depend>rospy</exec_depend>
   ```

**Compilar.** Rode `catkin_make --only-pkg-with-deps <nome_do_pacote>` na raiz do workspace e depois `source devel/setup.bash`.

O pacote [actions_quiz](Pacotes/exemplos/actions_quiz) cria a mensagem `CustomActionMsg.action` e o servidor de ação `/action_custom_msg_as`. O goal é uma string, `TAKEOFF` ou `LAND`: com `TAKEOFF` o drone decola, publicando no tópico `/drone/takeoff`, e com `LAND` ele pousa, publicando em `/drone/land`. Como feedback, o servidor publica uma vez por segundo qual das duas ações está em andamento. O result é vazio.

## Ferramentas de depuração

### Logs

O jeito mais simples de depurar é usar `print`, mas os logs do ROS fazem mais: além de mostrar a mensagem na tela, eles a guardam no ROS, onde dá para filtrar e ordenar as mensagens depois.

Todo sistema de log tem níveis de severidade, como mostra a figura:

![Níveis de log](imagens/log.png)

O ROS tem cinco níveis: `DEBUG`, `INFO`, `WARN`, `ERROR` e `FATAL`. Escolher um nível mostra as mensagens dele e dos níveis mais graves. Com o nível `ERROR`, por exemplo, aparecem as mensagens de `ERROR` e de `FATAL`; com `WARN`, aparecem `WARN`, `ERROR` e `FATAL`.

O tópico `/rosout` reúne os logs de todos os nós. Para ler:

```bash
rostopic echo /rosout
```

No pacote [my_log_print_example](Pacotes/exemplos/my_log_print_example), o nó `log_demo` é iniciado com `rospy.init_node('log_demo', log_level=rospy.DEBUG)`, o nível menos grave, que mostra todas as mensagens, e publica uma mensagem de cada nível a cada 2 segundos. Os valores aceitos em `log_level` são `rospy.DEBUG`, `rospy.INFO`, `rospy.WARN`, `rospy.ERROR` e `rospy.FATAL`.

### rqt_console

Com dez nós rodando, cada um publicando imagens, leituras do laser, ações, serviços e mensagens de depuração, achar o log que interessa no terminal fica difícil. O `rqt_console` mostra os logs numa janela, com filtros. Abra-o pelo terminal:

```bash
rqt_console
```

A janela tem três painéis:

![Janela do rqt_console](imagens/rqt%20console.jpg)

1. O primeiro mostra os logs, com a mensagem, a severidade, o nó que a gerou e outros dados.
2. O segundo filtra as mensagens do primeiro painel, escondendo as que atendem a um critério: nó, severidade ou uma palavra no texto. Para criar um filtro, clique no sinal de mais e escolha o tipo.
3. O terceiro destaca algumas mensagens sem esconder as outras.

A engrenagem branca no canto superior direito define quantas mensagens a janela guarda. Mantenha esse número baixo para não pesar no sistema.

### rqt_plot

O `rqt_plot` desenha gráficos em tempo real com os dados dos tópicos. Ele ajuda a conferir, por exemplo, se a inclinação e a velocidade do robô estão certas, se o torque numa junta do braço passou do normal ou se o laser está com leituras estranhas. O comando é:

```bash
rqt_plot
```

![Janela do rqt_plot](imagens/rqt_plot.jpg)

No campo de tópico, no canto superior esquerdo, digite o caminho até o dado que você quer plotar e aperte o sinal de mais. O dado precisa ser numérico. Cada sinal de mais acrescenta outro gráfico.

Para descobrir o caminho, veja a estrutura da mensagem: `rostopic info` mostra o tipo de mensagem do tópico, e `rosmsg show` mostra os campos desse tipo. O tópico `/joint_states`, com as juntas do robô, tem esta estrutura:

```text
std_msgs/Header header
string[] name
float64[] position
float64[] velocity
float64[] effort
```

Para plotar a velocidade da primeira junta, digite `/joint_states/velocity[0]`.

### rqt_graph

O `rqt_graph` desenha os nós em execução ligados pelos tópicos que eles usam. Ele responde perguntas como "meu nó está ligado ao tópico certo?" ou "por que não chega nada neste tópico?". Conexões que não são tópicos, como os serviços, não aparecem no gráfico. Abra-o com:

```bash
rqt_graph
```

![Janela do rqt_graph](imagens/rqt_graph.jpg)

Dois controles importam:

1. O botão de atualizar, que você aperta sempre que os nós em execução mudam.
2. As caixas de filtro ao lado dele. A primeira escolhe entre mostrar só os nós ou os nós com os tópicos; a segunda filtra pelo nome dos nós.

### rosbag

O `rosbag` grava num arquivo `.bag` as mensagens que passam pelos tópicos e depois as reproduz, como se o robô estivesse publicando de novo.

- Gravar tópicos específicos, no diretório atual:

  ```bash
  rosbag record -O nome_do_arquivo.bag /topico1 /topico2
  ```

- Gravar todos os tópicos:

  ```bash
  rosbag record -a
  ```

- Ver as informações gerais de uma gravação:

  ```bash
  rosbag info nome_do_arquivo.bag
  ```

- Reproduzir uma vez, ou em loop com `-l`:

  ```bash
  rosbag play nome_do_arquivo.bag
  rosbag play -l nome_do_arquivo.bag
  ```

Na reprodução, o rosbag publica os mesmos tópicos, com os mesmos dados e no mesmo ritmo da gravação. Basta um `roscore` rodando: os tópicos aparecem como se o robô estivesse ligado. Garanta, porém, que a fonte original (o robô real ou a simulação) não esteja publicando nos mesmos tópicos; senão, os dados gravados e os novos se misturam. Se você reproduz em loop e plota os dados no `rqt_plot`, o tempo volta ao início a cada repetição; limpe o gráfico para ver o período inteiro.

### RViz

O RViz mostra de forma visual o que está sendo publicado nos tópicos, venha da simulação ou do robô real: imagens, nuvens de pontos, leituras do laser, transformações, modelos de robôs e marcadores que você mesmo define. Ele abre com:

```bash
rosrun rviz rviz
```

- **Painel central**: o espaço 3D onde os dados aparecem. Gire a vista arrastando com o botão esquerdo do mouse, desloque com o botão do meio e aproxime ou afaste com o botão direito.
- **Painel de exibição, à esquerda**: onde você escolhe e configura o que aparece no painel central. Dois controles bastam no começo:
  - Em **Global Options**, o **Fixed Frame** define o frame (sistema de coordenadas) usado como referência para todos os dados.
  - O botão **Add** lista todos os tipos de elementos que o RViz sabe mostrar.

Para guardar a configuração, use o menu **File > Save Config As**; para carregá-la depois, **File > Open Config**.

## Navegação

Esta parte segue o curso [ROS Navigation in 5 Days](https://app.theconstruct.ai/courses/57). Para um robô navegar sozinho, ele precisa de um mapa do ambiente, saber onde está nesse mapa e calcular um caminho até o destino. O diagrama mostra como os nós da navegação se encadeiam:

```mermaid
flowchart LR
    L["Laser<br/>(/scan)"] --> G["slam_gmapping<br/>(cria o mapa)"]
    O["Odometria<br/>(/tf)"] --> G
    G --> SAV["map_saver<br/>(grava .pgm e .yaml)"]
    SAV --> SRV["map_server<br/>(fornece o mapa)"]
    SRV --> AM["amcl<br/>(estima a pose)"]
    L --> AM
    O --> AM
    AM --> MB["move_base<br/>(planejadores e costmaps)"]
    SRV --> MB
    GOAL["Goal<br/>(RViz ou código)"] --> MB
    MB -- "/cmd_vel" --> B["Base do robô"]
```

O mapeamento, à esquerda, é feito uma vez: o `slam_gmapping` monta o mapa com o laser e a odometria, e o `map_saver` grava o mapa em disco. Na navegação, o `map_server` lê esse mapa e o fornece aos outros nós; o `amcl` usa o mapa, o laser e a odometria para estimar onde o robô está; e o `move_base` recebe o goal, calcula o caminho e envia os comandos de velocidade para a base. As seções abaixo vão nessa ordem.

Os comandos desta parte usam as launch files das simulações do curso, como `turtlebot_navigation_gazebo` e `husky_navigation`. Num robô seu, troque-as pelas launch files equivalentes.

### Mapeamento

Para criar um mapa do zero com o TurtleBot da simulação:

1. Inicie o nó `slam_gmapping`, do pacote `gmapping`:

   ```bash
   roslaunch turtlebot_navigation_gazebo gmapping_demo.launch
   ```

2. Em outro terminal, abra o RViz com `rosrun rviz rviz`.
3. No RViz, clique em **Add** e escolha **LaserScan**. Nas propriedades dele, coloque o tópico em que o laser publica, por exemplo `/kobuki/laser/scan`. As leituras do laser somem da tela depois de um tempo, porque o RViz só guarda um número limitado de varreduras; o que fica é o mapa do passo 6.
4. Em **Global Options**, mude o **Fixed Frame** para `map`.
5. Para ver o robô, acrescente um **RobotModel**. Para ver todos os frames do robô, acrescente também um **TF**.
6. Clique em **Add**, escolha **Map** e, nas propriedades dele, coloque o tópico `/map`.
7. Salve a configuração do RViz em **File > Save Config As**. Da próxima vez, carregue-a em **File > Open Config**.
8. Abra o teleoperador de teclado e ande com o robô pelo ambiente. O mapa cresce à medida que o laser vê partes novas:

   ```bash
   roslaunch turtlebot_teleop keyboard_teleop.launch
   ```

Quando o mapa estiver completo, salve-o, como explica a seção [Salvar o mapa](#salvar-o-mapa).

#### O nó slam_gmapping

O pacote `gmapping` traz para o ROS o Gmapping, do projeto OpenSLAM. Ele faz SLAM (*Simultaneous Localization and Mapping*, mapear o ambiente e se localizar nele ao mesmo tempo) com base em laser, no nó `slam_gmapping`. Com os dados do laser e a odometria do robô, o nó cria um mapa de ocupação 2D, uma grade em que cada célula diz se aquele ponto está livre, ocupado ou desconhecido.

- **Tópicos que ele assina:**
  - `/scan` (`sensor_msgs/LaserScan`): as leituras do laser.
  - `/tf`: as transformações entre os frames do robô, incluindo a odometria.
- **O que ele publica:**
  - `/map` (`nav_msgs/OccupancyGrid`) e `/map_metadata` (`nav_msgs/MapMetaData`): o mapa e os metadados dele.
  - `/tf`: a transformação entre os frames `map` e `odom`, isto é, onde o robô está no mapa.
- **Serviço:** `~dynamic_map` (`nav_msgs/GetMap`), que devolve o mapa.

#### Parâmetros do slam_gmapping

O `slam_gmapping` tem muitos parâmetros para melhorar o mapeamento. Eles são lidos do servidor de parâmetros e podem ser definidos na própria launch file ou num arquivo YAML separado; os que você não definir ficam com o valor padrão. A [lista completa](https://docs.ros.org/en/hydro/api/gmapping/html/) está na documentação do gmapping. Os mais importantes são estes:

**Gerais:**

- `base_frame` (padrão `base_link`): o frame preso à base do robô.
- `map_frame` (padrão `map`): o frame preso ao mapa.
- `odom_frame` (padrão `odom`): o frame da odometria.
- `map_update_interval` (padrão 5.0): quantos segundos esperar entre uma atualização do mapa e a seguinte.

**Do laser:**

- `maxRange`: o alcance máximo do laser. Use um valor um pouco acima do alcance real do sensor.
- `maxUrange` (padrão 80.0): o alcance máximo aproveitado. Leituras mais distantes são cortadas nesse valor.
- `minimumScore` (padrão 0.0): a pontuação mínima para uma leitura do laser ser considerada boa.

**Tamanho inicial e resolução do mapa:**

- `xmin` (padrão -100.0), `ymin` (padrão -100.0), `xmax` (padrão 100.0) e `ymax` (padrão 100.0): os limites iniciais do mapa.
- `delta` (padrão 0.05): a resolução do mapa.

**Outros:**

- `linearUpdate` (padrão 1.0): quanto o robô precisa andar em linha reta para uma leitura do laser ser processada.
- `angularUpdate` (padrão 0.5): quanto o robô precisa girar para uma leitura do laser ser processada.
- `temporalUpdate` (padrão -1.0): quantos segundos esperar entre leituras do laser. Com -1.0, essa opção fica desligada.
- `particles` (padrão 30): o número de partículas do filtro.

Há dois jeitos de passar os parâmetros, e cada um tem um pacote de exemplo:

- Na launch file: em [my_mapping_launcher](Pacotes/exemplos/my_mapping_launcher), a launch file `my_gmapping_launch.launch` inicia o `slam_gmapping` com os parâmetros escritos nela, um por tag `param`.
- Num arquivo YAML: em [parametros_iniciais](Pacotes/exemplos/parametros_iniciais), a launch file `parametros_iniciais_launch.launch` carrega os parâmetros do arquivo `params/gmapping_params.yaml`. Para isso, basta esta linha dentro da tag `node`:

  ```xml
  <rosparam file="$(find parametros_iniciais)/params/gmapping_params.yaml" command="load" />
  ```

#### Salvar o mapa

O pacote `map_server`, também da Navigation Stack, traz o nó `map_saver`, que pega o mapa publicado no tópico `/map` e o grava em disco:

```bash
rosrun map_server map_saver -f nome_do_mapa
```

O comando cria dois arquivos no diretório em que você está: `nome_do_mapa.yaml`, com os metadados do mapa, e `nome_do_mapa.pgm`, a imagem com a grade de ocupação.

#### Os arquivos do mapa

O arquivo YAML tem seis campos. Este é o do mapa `lanchonete`, do pacote [provide_map](Pacotes/exemplos/provide_map):

```yaml
image: lanchonete.pgm
resolution: 0.050000
origin: [-12.200000, -15.400000, 0.000000]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
```

1. `image`: o nome do arquivo de imagem do mapa.
2. `resolution`: o tamanho de cada pixel, em metros. Aqui, 0,05 m: cada pixel representa 5 cm do ambiente.
3. `origin`: a posição (x, y) do pixel do canto inferior esquerdo do mapa e, no terceiro valor, a rotação. Sem rotação, o terceiro valor é 0.
4. `occupied_thresh`: pixels com probabilidade de ocupação acima deste limite (aqui, 0,65) são considerados totalmente ocupados.
5. `free_thresh`: pixels com probabilidade de ocupação abaixo deste limite (aqui, 0,196) são considerados totalmente livres.
6. `negate`: inverte as cores do mapa. Sem inversão (`0`), branco é livre e preto é ocupado.

O arquivo PGM (*Portable Gray Map*) é uma imagem em tons de cinza: branco é espaço livre, preto é obstáculo e cinza é área desconhecida. Ele abre em qualquer visualizador de imagens, e um editor como o GIMP serve para corrigir o mapa, por exemplo apagando um obstáculo que não existe mais.

#### Fornecer o mapa

O pacote `map_server` também tem o nó `map_server`, que lê um mapa do disco e o entrega a quem pedir:

- pelo serviço `/static_map` (`nav_msgs/GetMap`), que devolve o mapa;
- pelos tópicos `/map_metadata` (`nav_msgs/MapMetaData`), com os metadados, e `/map` (`nav_msgs/OccupancyGrid`), com a grade de ocupação.

Esses dois tópicos são *latched*: o ROS guarda a última mensagem publicada e a entrega a qualquer nó que assine o tópico depois, mesmo que ninguém publique de novo. Para criar um tópico latched no seu código, passe `latch=True` ao criar o publisher.

Para iniciar o `map_server` com um mapa:

```bash
rosrun map_server map_server nome_do_mapa.yaml
```

Se você não estiver no diretório do mapa, passe o caminho completo do arquivo YAML.

Exemplos:

- [provide_map](Pacotes/exemplos/provide_map): a launch file `start_provide_map.launch` inicia o `map_server` com o mapa `maps/lanchonete.yaml`, que passa a ser publicado nos tópicos `/map_metadata` e `/map` e no serviço `/static_map`. Para conferir, rode `rostopic list | grep map` e `rosservice list | grep map`.
- [get_map_data](Pacotes/exemplos/get_map_data): o nó `call_map_service.py` chama o serviço `/static_map` oferecido no exemplo anterior e mostra as dimensões e a resolução do mapa.

### Localização

Para navegar, o robô precisa saber a cada momento em que ponto do mapa está e para onde está virado. O nó `amcl` (*Adaptive Monte Carlo Localization*) faz isso: ele combina as leituras do laser, a odometria e o mapa e estima a pose do robô (posição e orientação). Quanto mais o robô anda, mais dados o `amcl` acumula e mais precisa fica a estimativa.

O `amcl` publica a pose estimada no tópico `/amcl_pose`. Para ver a pose atual:

```bash
rostopic echo -n1 /amcl_pose
```

Exemplos:

- [my_amcl_launcher](Pacotes/exemplos/my_amcl_launcher): a launch file `change_map.launch` inicia o `map_server`, com o mapa `playpen_map.yaml` da pasta `maps` do pacote `husky_navigation`, e o `amcl`, com os parâmetros escritos na própria launch file.
- [params_amcl](Pacotes/exemplos/params_amcl): a launch file `my_amcl_launch.launch` faz o mesmo, mas carrega os parâmetros do `amcl` do arquivo `params/my_amcl_params.yaml`.
- [get_position](Pacotes/exemplos/get_position): a launch file `start_get_position.launch` inicia o nó `service_server`, que assina o tópico `/amcl_pose` e oferece o serviço `/get_pose_service`. Quando o serviço é chamado, o nó imprime a última pose recebida no próprio terminal. Para chamá-lo, rode em outro terminal `rosservice call /get_pose_service "{}"`.

#### Serviços do amcl

- Oferecido pelo `amcl`: `global_localization` (`std_srvs/Empty`). Começa a localização global, espalhando as partículas ao acaso por todo o espaço livre do mapa. Cada partícula é um palpite de onde o robô pode estar.
- Chamado pelo `amcl`: `static_map` (`nav_msgs/GetMap`). O `amcl` usa esse serviço para buscar o mapa usado na localização com o laser.

No pacote [initialize_particles](Pacotes/exemplos/initialize_particles), o nó `init_particles_caller.py` chama o serviço `/global_localization` para espalhar as partículas, que aparecem no tópico `/particlecloud`. Em seguida, o nó `square_move.py` faz o robô andar em quadrado e calcula a média de três valores da covariância publicada em `/amcl_pose`:

> covariância média = (variância em x + variância em y + variância da rotação em torno de z) ÷ 3

A covariância vem como uma lista de 36 números (uma matriz 6 × 6), e esses três valores são as posições 0, 7 e 35 da lista. Se a média ficar abaixo de 0,65, o robô está bem localizado e o programa termina; se ficar acima, ele repete tudo: espalha as partículas, anda em quadrado e calcula de novo. O limite de 0,65 e as posições da lista estão no código do `square_move.py`.

#### Visualizar a localização no RViz

No RViz, a localização usa três exibições: **LaserScan**, **Map** e **PoseArray**.

1. Inicie o `amcl` da simulação do Husky:

   ```bash
   roslaunch husky_navigation amcl_demo.launch
   ```

2. Em outro terminal, abra o RViz com `rosrun rviz rviz`.
3. Clique em **Add** e escolha **PoseArray**. Nas propriedades, coloque o tópico da nuvem de partículas, normalmente `/particlecloud`. Para ver também o robô, acrescente um **RobotModel** ou um **TF**.
4. Em **Global Options**, mude o **Fixed Frame** para `map`.
5. Acrescente um **LaserScan** com o tópico do laser, por exemplo `/scan`.
6. Acrescente um **Map** com o tópico `/map`.
7. Salve a configuração do RViz.

Para conferir se a localização funciona, ande com o robô pelo ambiente: a nuvem de partículas deve ir se concentrando em volta da posição real dele.

#### Parâmetros do amcl

Os parâmetros do `amcl` podem ir na launch file ou num arquivo YAML. A [lista completa](https://wiki.ros.org/amcl) está na wiki do ROS; abaixo vão os principais.

**Gerais:**

- `odom_model_type` (padrão `diff`): o modelo de odometria: `diff`, `omni`, `diff-corrected` ou `omni-corrected`.
- `odom_frame_id` (padrão `odom`): o frame da odometria.
- `base_frame_id` (padrão `base_link`): o frame da base do robô.
- `global_frame_id` (padrão `map`): o frame publicado pelo sistema de localização.
- `use_map_topic` (padrão `false`): se o nó pega o mapa do tópico (`true`) ou chamando o serviço (`false`).

**Do filtro de partículas:**

- `min_particles` (padrão 100) e `max_particles` (padrão 5000): o número mínimo e máximo de partículas.
- `kld_err` (padrão 0.01): o erro máximo aceito entre a distribuição real e a estimada.
- `update_min_d` (padrão 0.2): quantos metros o robô precisa andar para o filtro ser atualizado.
- `update_min_a` (padrão π/6): quantos radianos o robô precisa girar para o filtro ser atualizado.
- `resample_interval` (padrão 2): quantas atualizações do filtro acontecem antes de uma reamostragem.
- `transform_tolerance` (padrão 0.1): quantos segundos somar ao horário da transformação publicada, para indicar que ela continua válida por esse tempo.
- `gui_publish_rate` (padrão -1.0): a taxa máxima, em Hz, de publicação das leituras e caminhos para visualização. Com -1.0, fica desligada.

**Do laser:**

- `laser_min_range` (padrão -1.0) e `laser_max_range` (padrão -1.0): o alcance mínimo e máximo das leituras consideradas. Com -1.0, vale o alcance informado pelo próprio laser.
- `laser_max_beams` (padrão 30): quantos feixes, igualmente espaçados, de cada leitura entram na atualização do filtro.
- `laser_z_hit` (padrão 0.95), `laser_z_short` (padrão 0.1), `laser_z_max` (padrão 0.05) e `laser_z_rand` (padrão 0.05): os pesos das partes `z_hit`, `z_short`, `z_max` e `z_rand` do modelo do laser.

### Planejamento de trajetória

O planejamento de trajetória (*path planning*) diz ao robô para onde ir e como chegar lá. Ele recebe a posição atual do robô e a posição de destino e devolve o melhor caminho até esse ponto.

Como vários nós trabalham juntos no planejamento, há muitos parâmetros, divididos nestes arquivos:

- `move_base_params.yaml`
- `global_planner_params.yaml`
- `local_planner_params.yaml`
- `common_costmap_params.yaml`
- `global_costmap_params.yaml`
- `local_costmap_params.yaml`

#### Visualizar o planejamento no RViz

No RViz, o planejamento usa três elementos: **Map** (para os costmaps), **Path** (para os planos) e as ferramentas 2D.

1. Inicie o `move_base` da simulação do Husky:

   ```bash
   roslaunch husky_navigation move_base_demo.launch
   ```

2. Em outro terminal, abra o RViz com `rosrun rviz rviz`.
3. Para ver os [costmaps](#costmaps), clique em **Add** e escolha **Map**. Com o tópico `/move_base/global_costmap/costmap`, ele mostra o costmap global; com `/move_base/local_costmap/costmap`, o costmap local.
4. Para ver os planos, clique em **Add** e escolha **Path**. Com o tópico `/move_base/NavfnROS/plan`, ele mostra o plano global; com `/move_base/DWAPlannerROS/local_plan`, o plano local.
5. Em **Global Options**, mude o **Fixed Frame** para `map`. Sem isso, as ferramentas 2D não funcionam.
6. Salve a configuração.
7. Use a ferramenta **2D Pose Estimate** para dizer ao robô onde ele está.
8. Use a ferramenta **2D Nav Goal** para mandar o robô até um ponto.

### Navigation Stack e move_base

A Navigation Stack é o conjunto de nós e algoritmos do ROS que leva o robô de um ponto a outro desviando dos obstáculos do caminho. Ela recebe a posição atual do robô, o destino, a odometria (de encoders das rodas, IMU, GPS etc.) e os dados de um sensor como o laser, e devolve os comandos de velocidade que a base do robô precisa para chegar ao destino.

![Blocos da Navigation Stack](imagens/navstack.png)

Na figura, o retângulo grande é o nó `move_base`. Os blocos azuis são os que dependem do robô e que você precisa fornecer; os brancos e cinzas já vêm com a Navigation Stack (os cinzas são opcionais). Os blocos azuis são:

- **Odometry source**: a odometria dá a posição do robô em relação ao ponto de partida. Ela vem de encoders das rodas, IMU ou câmeras (odometria visual) e é publicada como mensagem `nav_msgs/Odometry`, que pode trazer a posição e a velocidade do robô.
- **Sensor sources**: os sensores servem para localizar o robô no mapa (o laser, por exemplo) e para detectar obstáculos no caminho (laser, sonares ou nuvens de pontos).
- **Sensor transforms**: os dados de cada sensor precisam ser referenciados a um frame comum, normalmente o `base_link`, para que dados de sensores diferentes possam ser comparados. O robô publica a relação entre o frame principal dele e os frames dos sensores usando as transformações do ROS (veja [Transformações entre frames](#transformações-entre-frames)).
- **Base controller**: converte a saída da Navigation Stack, uma mensagem `geometry_msgs/Twist` no tópico `/cmd_vel`, nas velocidades dos motores do robô.

O nó `move_base` leva o robô da posição atual até a posição de destino. Ele é um servidor de ação do tipo `SimpleActionServer` que recebe o destino como uma mensagem `geometry_msgs/PoseStamped`; por isso, dá para enviar destinos a ele com um `SimpleActionClient`. O tópico `move_base/goal` é a entrada da Navigation Stack: é por ele que chega o destino. Estes são os tópicos do servidor de ação do `move_base`:

- `move_base/goal` (`move_base_msgs/MoveBaseActionGoal`)
- `move_base/cancel` (`actionlib_msgs/GoalID`)
- `move_base/feedback` (`move_base_msgs/MoveBaseActionFeedback`)
- `move_base/status` (`actionlib_msgs/GoalStatusArray`)
- `move_base/result` (`move_base_msgs/MoveBaseActionResult`)

Exemplos:

- [send_goals](Pacotes/exemplos/send_goals): o cliente de ação `send_goal_client.py` envia um goal ao `move_base` pelo tópico `/move_base/goal` e leva o robô até um ponto escolhido.
- [move_base_parametros](Pacotes/exemplos/move_base_parametros): os parâmetros do `move_base` estão no arquivo `my_move_base_params.yaml`; os do costmap global, em `my_global_costmap_params.yaml`; os do costmap local, em `my_local_costmap_params.yaml`; e os comuns aos dois costmaps, em `my_common_costmap_params.yaml`.

### Planejador global

Quando o `move_base` recebe um goal novo, ele o passa na hora para o planejador global (*global planner*), que calcula um caminho seguro até o destino. Esse caminho é calculado antes de o robô começar a andar, então **não leva em conta o que os sensores veem durante o trajeto**. Cada caminho novo é publicado no tópico `plan` do planejador; com o Navfn, é o `/move_base/NavfnROS/plan` usado no RViz.

#### Trocar o planejador global

O planejador global usado pelo `move_base` é definido no parâmetro `base_global_planner`. No arquivo de parâmetros, escolha uma destas linhas:

```yaml
base_global_planner: "navfn/NavfnROS"                 # planejador Navfn
base_global_planner: "carrot_planner/CarrotPlanner"   # planejador Carrot
base_global_planner: "global_planner/GlobalPlanner"   # planejador GlobalPlanner
```

Na launch file, o mesmo valor pode vir de um argumento:

```xml
<arg name="base_global_planner" default="navfn/NavfnROS"/>
```

Para confirmar qual planejador está em uso, rode `rosparam get /move_base/base_global_planner`.

#### Parâmetros do Navfn

No arquivo YAML, os parâmetros do Navfn ficam sob o nome `NavfnROS`:

```yaml
NavfnROS:
  allow_unknown: true      # permite planos que atravessem áreas desconhecidas
  default_tolerance: 0.1   # tolerância em torno do ponto de destino
```

Os que mais importam:

- `allow_unknown` (padrão `true`): se o Navfn pode criar planos que passem por áreas desconhecidas. Se você usa um costmap em camadas com uma camada de voxel ou de obstáculos, ligue também o parâmetro `track_unknown_space` dessa camada; senão, ela trata toda área desconhecida como livre, e o Navfn passa por ela sem restrição.
- `planner_window_x` (padrão 0.0) e `planner_window_y` (padrão 0.0): o tamanho, em x e em y, de uma janela opcional que restringe o planejador a uma parte de um costmap grande.
- `default_tolerance` (padrão 0.0): a tolerância em volta do destino. O Navfn tenta chegar o mais perto possível do destino, mas nunca mais longe que essa distância.
- `visualize_potential` (padrão `false`): se a área de potencial calculada pelo Navfn é publicada como `PointCloud2`, para visualização.

### Planejador local

Com o caminho calculado, o planejador global o envia ao planejador local (*local planner*), que executa cada trecho dele. Dado o plano global e um mapa, o planejador local gera os comandos de velocidade que movem o robô.

Ao contrário do planejador global, o local **acompanha a odometria e o laser** e escolhe um plano local sem colisões. Assim, ele recalcula o caminho durante o trajeto para desviar de obstáculos e ainda chegar ao destino.

O plano local é publicado no tópico `local_plan` do planejador, e a parte do plano global que ele está seguindo, no tópico `global_plan`. Com o DWA, os tópicos são `/move_base/DWAPlannerROS/local_plan` e `/move_base/DWAPlannerROS/global_plan`.

#### Trocar o planejador local

O planejador local é definido no parâmetro `base_local_planner`. No arquivo de parâmetros, escolha uma destas linhas:

```yaml
base_local_planner: "base_local_planner/TrajectoryPlannerROS"   # Trajectory Rollout, do base_local_planner
base_local_planner: "dwa_local_planner/DWAPlannerROS"           # DWA
base_local_planner: "eband_local_planner/EBandPlannerROS"       # EBand
base_local_planner: "teb_local_planner/TebLocalPlannerROS"      # TEB
```

Ou na launch file:

```xml
<arg name="base_local_planner" default="dwa_local_planner/DWAPlannerROS"/>
```

Para confirmar qual planejador local está em uso, rode `rosparam get /move_base/base_local_planner`.

#### Parâmetros do DWAPlannerROS

No pacote [move_base_parametros](Pacotes/exemplos/move_base_parametros), os parâmetros do DWA ficam no arquivo `my_move_base_params.yaml`, sob o nome `DWAPlannerROS`. Os mais usados estão abaixo, agrupados por assunto.

**Configuração do robô:**

- `acc_lim_x` (padrão 2.5): o limite de aceleração em x, em m/s².
- `acc_lim_th` (padrão 3.2): o limite de aceleração de rotação, em rad/s².
- `max_vel_trans` (padrão 0.55) e `min_vel_trans` (padrão 0.1): a velocidade de translação máxima e mínima, em valor absoluto, em m/s.
- `max_vel_x` (padrão 0.55) e `min_vel_x` (padrão 0.0): a velocidade máxima e mínima em x, em m/s. Um valor negativo permite andar de ré.
- `max_vel_theta` (padrão 1.0) e `min_vel_theta` (padrão 0.4): a velocidade de rotação máxima e mínima, em valor absoluto, em rad/s.

**Tolerância no destino:**

- `yaw_goal_tolerance` (padrão 0.05): a tolerância de orientação ao chegar ao destino, em radianos.
- `xy_goal_tolerance` (padrão 0.10): a tolerância de posição em x e y ao chegar ao destino, em metros.
- `latch_xy_goal_tolerance` (padrão `false`): se `true`, depois que o robô atinge a posição xy do destino, ele só gira no lugar, mesmo que saia da tolerância de posição enquanto gira.

**Simulação das trajetórias:**

- `sim_time` (padrão 1.7): por quantos segundos à frente as trajetórias são simuladas. Quanto maior, mais longo o plano local e maior o uso de processamento.
- `sim_granularity` (padrão 0.025): a distância, em metros, entre os pontos de uma trajetória simulada.
- `vx_samples` (padrão 3), `vy_samples` (padrão 10) e `vtheta_samples` (padrão 20): quantas velocidades são testadas em x, em y e na rotação.

**Pontuação das trajetórias:**

- `path_distance_bias` (padrão 32.0): o peso de ficar perto do caminho recebido.
- `goal_distance_bias` (padrão 24.0): o peso de chegar ao destino local; também influi na velocidade.
- `occdist_scale` (padrão 0.01): o peso de evitar obstáculos.

### Costmaps

Um costmap é uma grade que mostra onde o robô pode estar com segurança. Cada célula tem um valor inteiro de 0 a 255, com estes valores especiais:

- 255 (`NO_INFORMATION`): sem informação.
- 254 (`LETHAL_OBSTACLE`): obstáculo; o robô colide se estiver ali.
- 253 (`INSCRIBED_INFLATED_OBSTACLE`): perto o bastante de um obstáculo para o robô colidir.
- 0 (`FREE_SPACE`): livre.

Há dois costmaps, e a diferença está em como cada um é construído:

- O **costmap global** é criado a partir do mapa estático. O planejador global o usa para calcular o caminho.
- O **costmap local** é criado a partir das leituras dos sensores do robô. O planejador local o usa para calcular os planos locais.

Os costmaps assinam os tópicos dos sensores e se atualizam com os dados que chegam. Cada sensor serve para **marcar** obstáculos (inserir no costmap), **limpar** obstáculos (remover do costmap) ou as duas coisas. Marcar é só mudar o custo de uma célula da grade. Limpar é traçar, para cada leitura, um raio da origem do sensor até o ponto lido e liberar as células no caminho. As duas operações são configuradas na camada de obstáculos.

Para organizar a configuração, os costmaps usam camadas: blocos de parâmetros relacionados, como o mapa estático, os obstáculos detectados e a inflação. As camadas são acrescentadas na lista `plugins` dos arquivos `global_costmap_params.yaml` e `local_costmap_params.yaml`, e os parâmetros de cada camada ficam no `common_costmap_params.yaml`. Cada item da lista `plugins` tem um `name`, que é o nome da camada e o namespace dos parâmetros dela, e um `type`, que é o plugin (o código) usado:

```yaml
plugins:
    - {name: static_map,       type: "costmap_2d::StaticLayer"}
    - {name: inflation,        type: "costmap_2d::InflationLayer"}
```

#### Costmap global

O costmap global nasce do mapa estático criado na seção [Mapeamento](#mapeamento): ele copia a largura, a altura e os obstáculos do mapa. Essa configuração costuma ser usada junto com um sistema de localização, como o `amcl`. Um exemplo de `global_costmap_params.yaml`:

```yaml
global_frame: map
rolling_window: false

plugins:
  - {name: static, type: "costmap_2d::StaticLayer"}
  - {name: inflation, type: "costmap_2d::InflationLayer"}
```

Os principais parâmetros são:

- `global_frame` (padrão `map`): o frame global em que o costmap trabalha.
- `robot_base_frame` (padrão `base_link`): o frame da base do robô.
- `rolling_window` (padrão `false`): se o costmap é uma janela que acompanha o robô. Com `false`, o costmap é inicializado a partir do mapa estático, que é o que se quer no costmap global.
- `plugins`: a lista de camadas, como explicado acima.

#### Costmap local

O costmap local é criado direto das leituras dos sensores. Ele tem uma largura e uma altura definidas por você e mantém o robô no centro, atualizando os obstáculos enquanto o robô anda. Os principais parâmetros são:

- `global_frame`: o frame global em que o costmap trabalha. No costmap local, use `odom`, porque não há mapa estático.
- `robot_base_frame`: o frame da base do robô.
- `rolling_window`: se o costmap é uma janela que acompanha o robô. No costmap local, use `true`: o costmap é montado com as leituras dos sensores, e não a partir do mapa estático.
- `update_frequency` (padrão 5.0): a frequência de atualização do mapa, em Hz.
- `width` (padrão 10) e `height` (padrão 10): a largura e a altura do costmap.
- `plugins`: a lista de camadas.

No costmap local, as camadas mais comuns são a de obstáculos (`costmap_2d::ObstacleLayer`), para desviar de obstáculos, e a de inflação (`costmap_2d::InflationLayer`), para inflar os obstáculos:

```yaml
plugins:
    - {name: obstacle_layer,      type: "costmap_2d::ObstacleLayer"}
    - {name: inflation_layer,     type: "costmap_2d::InflationLayer"}
```

**Atenção ao plugin da camada de obstáculos.** Nos arquivos do curso, a camada de obstáculos usa o plugin `costmap_2d::ObstacleLayer` no costmap local e o `costmap_2d::VoxelLayer` no global. Confira qual plugin cada costmap usa: trocar um pelo outro é um erro comum na navegação.

#### Parâmetros comuns dos costmaps

Estes parâmetros valem para os dois costmaps:

- `footprint`: o contorno da base do robô, como uma lista de pontos `[[x0, y0], [x1, y1], [x2, y2], ...]`. Ele é usado para calcular os raios dos círculos inscrito e circunscrito, que definem quanto inflar os obstáculos para esse robô. Por segurança, use um contorno um pouco maior que o real.
- `robot_radius`: para um robô redondo, use este parâmetro no lugar do `footprint`.
- Os parâmetros de cada camada, explicados a seguir.

**Camada de obstáculos.** Faz as operações de marcar e limpar. Para configurá-la, dê um nome à camada e defina o parâmetro `observation_sources`, uma lista de nomes de fontes de dados separados por espaços:

```yaml
obstacles_laser:                 # nome da camada
    observation_sources: laser   # uma fonte de dados, chamada laser
```

Cada fonte listada em `observation_sources` (aqui, `laser`) ganha um namespace com estes parâmetros:

- `topic` (padrão: o nome da fonte): o tópico de onde chegam os dados do sensor.
- `data_type` (padrão `PointCloud`): o tipo de mensagem do tópico. Só são aceitos `PointCloud`, `PointCloud2` e `LaserScan`.
- `clearing` (padrão `false`): se a fonte é usada para limpar obstáculos.
- `marking` (padrão `true`): se a fonte é usada para marcar obstáculos.
- `inf_is_valid` (padrão `false`): aceita valores infinitos (`Inf`) nas mensagens `LaserScan`, convertendo-os para o alcance máximo do laser.
- `max_obstacle_height` (padrão 2.0): a altura máxima, em metros, de um obstáculo inserido no costmap. Use um valor um pouco acima da altura do robô.
- `obstacle_range` (padrão 2.5): a distância máxima, em metros, em que um obstáculo é inserido no costmap.
- `raytrace_range` (padrão 3.0): a distância, em metros, até onde os raios de limpeza são traçados.

O arquivo `my_common_costmap_params.yaml` do pacote [move_base_parametros](Pacotes/exemplos/move_base_parametros) define a fonte `laser` assim:

```yaml
laser: {data_type: LaserScan, clearing: true, marking: true, topic: scan, inf_is_valid: true, obstacle_range: 5.5}
```

**Camada de inflação.** Infla cada célula com obstáculo, criando uma margem de segurança em volta dela:

- `inflation_radius` (padrão 0.55): até quantos metros do obstáculo os custos são inflados.
- `cost_scaling_factor` (padrão 10.0): o fator de escala aplicado aos custos durante a inflação.

**Camada estática.** Entrega o mapa estático aos costmaps que precisam dele, como o global:

- `map_topic` (padrão `map`): o tópico de onde o costmap recebe o mapa estático.

### Comportamentos de recuperação

Às vezes o robô fica preso no meio de uma trajetória. Para esses casos, a Navigation Stack tem comportamentos de recuperação (*recovery behaviors*) que tentam destravá-lo: o **Rotate Recovery** e o **Clear Costmap**. Eles são ligados pelo parâmetro `recovery_behavior_enabled` (padrão `true`) do `move_base`.

#### Rotate Recovery

O robô gira 360 graus no lugar, tentando liberar o espaço em volta e achar um caminho livre para continuar. Os parâmetros que ajustam esse comportamento são:

- `sim_granularity` (padrão 0.017): a distância, em radianos, entre as verificações de obstáculo durante o giro. O padrão equivale a 1 grau.
- `frequency` (padrão 20.0): a frequência, em Hz, com que os comandos de velocidade são enviados à base.

E estes, do planejador local, também influem no giro:

- `yaw_goal_tolerance` (padrão 0.05): a tolerância de orientação ao chegar ao destino, em radianos.
- `acc_lim_th` (padrão 3.2): o limite de aceleração de rotação, em rad/s².
- `max_rotational_vel` (padrão 1.0): a velocidade de rotação máxima, em rad/s.
- `min_in_place_rotational_vel` (padrão 0.4): a velocidade de rotação mínima nos giros no lugar, em rad/s.

#### Clear Costmap

Limpa os obstáculos do costmap local que estão fora de uma região em volta do robô, fazendo o costmap local voltar ao estado do global. Use com cuidado: os obstáculos apagados ficam **invisíveis para o robô**, que pode acabar batendo neles.

### Configuração do robô

Para criar um mapa bom, o sistema precisa saber onde o laser está montado no robô, para onde ele aponta, onde ficam as rodas e assim por diante. Essas informações ficam nos arquivos URDF (*Unified Robot Description Format*), um formato XML que descreve as partes do robô, as dimensões, a cinemática, a dinâmica e os sensores. Os arquivos URDF de um robô costumam ficar num pacote chamado `<nome_do_robô>_description`.

Veja como o laser do robô Kobuki é descrito no URDF:

```xml
<joint name="laser_sensor_joint" type="fixed">
    <origin xyz="0.0 0.0 0.435" rpy="0 0 0"/>
    <parent link="base_link"/>
    <child link="laser_sensor_link"/>
</joint>

<link name="laser_sensor_link">
        <inertial>
                <mass value="1e-5"/>
                <origin xyz="0 0 0" rpy="0 0 0"/>
                <inertia ixx="1e-6" ixy="0" ixz="0" iyy="1e-6" iyz="0" izz="1e-6"/>
        </inertial>
        <collision>
                <origin xyz="0 0 0" rpy="0 0 0"/>
                <geometry>
                        <box size="0.1 0.1 0.1"/>
                </geometry>
        </collision>
        <visual>
                <origin xyz="0 0 0" rpy="0 0 0"/>
                <geometry>
                        <mesh filename="package://hokuyo/meshes/hokuyo.dae"/>
                </geometry>
        </visual>
</link>
```

Esse trecho define:

- A posição e a orientação do laser em relação à base do robô (`base_link`), na tag `joint`.
- Os valores de inércia, na tag `inertial`.
- A forma usada nos cálculos de colisão, que dá ao laser a física real, na tag `collision`.
- A aparência do laser, só para visualização, na tag `visual`.

#### Mudar parâmetros com o rqt_reconfigure

Além de editar os arquivos YAML, dá para mudar os parâmetros dinâmicos com o sistema rodando, pelo `rqt_reconfigure`:

1. Abra a ferramenta:

   ```bash
   rosrun rqt_reconfigure rqt_reconfigure
   ```

2. Abra o grupo `move_base`.
3. Escolha o grupo de parâmetros e altere os valores.

### Transformações entre frames

Para usar as leituras do laser, o robô precisa saber onde (posição e orientação) o laser está montado. Essa informação é uma transformação entre frames: ela diz como converter um dado expresso num frame para outro frame.

Por exemplo, se o laser detecta um obstáculo 3 cm à frente, o obstáculo está a 3 cm do laser, e não do centro do robô (o frame que costuma se chamar `base_link`). Para saber a distância até o centro do robô, é preciso transformar esses 3 cm do frame do laser para o frame `base_link`. Sem essa transformação, o robô não tem como saber se o obstáculo está à frente, atrás ou ao lado dele.

Para montar essa transformação, defina dois frames: um no centro do laser, chamado `base_laser`, e outro no centro do robô, chamado `base_link`. Na navegação, o centro do robô deve ficar no centro de rotação dele.

![Frames base_laser e base_link](imagens/base%20link.png)

Depois, defina a relação entre os dois frames. Na figura, o laser fica acima e um pouco à frente do centro do robô. Se ele estiver, por exemplo, 10 cm à frente (eixo x) e 20 cm acima (eixo z) do centro, é essa relação que você informa ao ROS. Ela é a transformação entre o laser e o robô.

Para o `slam_gmapping` funcionar, o robô precisa fornecer duas transformações:

- entre o frame do laser e o `base_link`, normalmente fixa e publicada por um `robot_state_publisher` ou por um `static_transform_publisher` do pacote `tf`;
- entre o `base_link` e o `odom`, normalmente publicada pelo sistema de odometria.

Como o robô consulta essas informações o tempo todo, elas são publicadas numa árvore de transformações, que funciona como um banco de dados com as transformações entre todos os frames do robô. Para ver a árvore do sistema em execução, rode o comando abaixo; ele gera um PDF com o desenho da árvore:

```bash
rosrun tf2_tools view_frames.py
```

#### Publicar a transformação entre o laser e a base

Há duas formas de publicar uma transformação: com o `static_transform_publisher` ou com um *transform broadcaster* no seu código. O `static_transform_publisher` é a mais rápida: é um nó pronto que publica uma transformação a partir da linha de comando.

```bash
rosrun tf static_transform_publisher x y z yaw pitch roll frame_id child_frame_id period_in_ms
```

- `x y z`: o deslocamento, em metros.
- `yaw pitch roll`: as rotações, em radianos.
- `frame_id` e `child_frame_id`: o frame pai e o frame filho.
- `period_in_ms`: o intervalo entre publicações, em milissegundos. Com 100, a transformação é publicada a cada 100 ms, ou 10 vezes por segundo (1000 ms ÷ 100 ms).

Por exemplo, para publicar a cada 100 ms uma transformação entre `map` e `odom` sem deslocamento nem rotação:

```bash
rosrun tf static_transform_publisher 0 0 0 0 0 0 map odom 100
```

O mesmo nó pode ser iniciado por uma launch file:

```xml
<launch>
    <node pkg="tf" type="static_transform_publisher" name="name_of_node"
          args="x y z yaw pitch roll frame_id child_frame_id period_in_ms">
    </node>
</launch>
```

No pacote [transform_tree_kinect](Pacotes/exemplos/transform_tree_kinect), a launch file `transform_kinect.launch` inicia um `static_transform_publisher` com os argumentos `1 0 0 0 0 0 base_link kinect_link 30`: a câmera Kinect fica 1 metro à frente do `base_link`, sem rotação, e a transformação é publicada a cada 30 ms.

Normalmente as transformações do robô vêm dos arquivos URDF. Publicá-las à parte faz sentido em casos como estes:

- um sensor acrescentado ao robô por pouco tempo;
- um sensor que não faz parte do robô, mas envia dados para ele.

### Requisitos de hardware

A Navigation Stack é genérica e funciona com quase qualquer robô móvel, mas alguns cuidados com o hardware melhoram o resultado:

- Ela funciona melhor em robôs de tração diferencial e em robôs holonômicos (que andam em qualquer direção). O robô deve ser controlado por comandos de velocidade com velocidade linear em x e y e velocidade angular em z.
- O robô precisa de um laser planar montado em algum ponto dele. O laser é usado para construir o mapa e para a localização.
- O desempenho é melhor em bases quadradas ou redondas.
