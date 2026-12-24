# Drone VR (Quest 2)

## O que funciona com cada drone
| Drone (veja o nome do app no manual) | Imagem | Controle |
|---|---|---|
| DJI/Ryze Tello | sim | sim |
| Pixhawk/ArduPilot (MAVLink, UDP 14550) | MJPEG ou WebRTC | sim |
| App WiFi UAV (E58, LH-X20, K417, V88, D16) | sim | sim |
| HiTurbo S20 / Loiley S29 (com.vison.macrochip) | sim | sim |
| App RC UFO / KY UFO (E88 Pro) | com ffmpeg na ponte | sim |
| App WIFI_CAM (E88 / E58) | sim | sim |
| DJI Neo, Mini, Air, Mavic | não direto | não (Neo e Mini: só simulador) |
| FPV analógico | se o Quest listar o receptor USB | não |

**Os quatro brinquedos não foram testados em aparelho real.** Teste sem hélices primeiro. Os
protocolos seguem o projeto [turbodrone](https://github.com/marshallrichards/turbodrone)
(Apache-2.0). Clones com o mesmo modelo na caixa podem usar outro protocolo.

Em alguns brinquedos decolar e pousar são o mesmo comando: se o drone e o app discordarem, use a
emergência. Se o Quest desconectar em voo, a ponte baixa o acelerador por 6 s. Não feche a ponte
com o drone no ar.

## No Linux
    cd ~/Documentos/Codigos_Quest
    python3 ponte.py

Só para treinar no computador, basta abrir o index.html no navegador.
O simulador é aproximado: ajuda nos reflexos, mas não reproduz o voo exato de cada modelo.

## Instalação no celular (Termux)
    pkg install python openssl-tool ffmpeg
    mkdir -p ~/Codigos_Quest && cd ~/Codigos_Quest
    # copie ponte.py e index.html para cá
    python ponte.py

1. Ligue o drone e conecte o celular **e** o Quest ao Wi-Fi do drone (ou todos na mesma rede).
2. No navegador do Quest, abra o endereço https que a ponte mostrar. No aviso de certificado: Avançado > continuar.
3. Toque em **Drone real**, digite o PIN e use **Buscar drone** ou escolha o modelo e **Conectar**.
4. Toque em **Entrar em VR**.

## Controles (modo 2)
- Segure um GRIP para liberar os analógicos. Soltou, o drone recebe comando zero.
- Segure A 1 s: decolar (Tello) / armar (ArduPilot, só em AltHold, Loiter ou PosHold).
- B: pousar. Y: trocar a visão no treino, voltar (RTL) no real. X: centralizar.
- No treino: gatilho direito reinicia, gatilho esquerdo muda a lição.
- Sem grip: analógico direito muda o FOV da câmera FPV; esquerdo muda o tamanho da tela.
- Os dois analógicos apertados: emergência, corta os motores e o drone cai.

## Ordem de teste
1. Aba **Treino**, no Quest: escolha o modelo e faça as lições 1 a 4.
2. Drone real **sem hélices** (confira o sentido de cada eixo).
3. Voo baixo, área aberta, potência em 30%.

Com o headset você perde a visão direta do drone: tenha um observador ao lado e confira as regras da ANAC/DECEA antes de voar fora de casa.

## No celular
Aparecem dois joysticks na tela: o esquerdo controla altura e giro, o direito frente e lados.
Ao soltar o dedo, o comando volta ao centro.

## Girar o drone virando o rosto (Quest)
Marque "Virar o rosto gira o drone" antes de entrar no VR. Só age com o grip pressionado; a referência
é a direção em que você olha ao apertar. Folga de 15° no centro, giro máximo a partir de 45°.
O analógico de giro tem prioridade. Teste primeiro no simulador: o atraso do vídeo pode dar enjoo.

## Física do simulador
Cada modelo tem balanço, inércia e resposta próprios. Mini, Neo, Tello e Pixhawk seguram a posição;
FPV e brinquedos deslizam quando você solta o analógico. Há efeito solo, sacudida ao descer reto e rápido
e, com "Vento" marcado, rajadas. Os valores são aproximações para treino, não dados de fabricante.

## Modelos 3D
Neo, Mini 4K, Tello, Pixhawk, hexacóptero ArduPilot, E58, V88, K417 e E88 Pro têm modelo próprio no
simulador (aproximados, sem logotipos, ampliados para enxergar bem). FPV, S20/S29 e genérico usam o modelo simples.

## Prédios e telhados
Dá para pousar em qualquer telhado; alguns têm heliponto (H). Toque leve ricocheteia, batida forte derruba.
A área de voo vai até 100 m do centro. Mini 4K, Neo e Tello usam as velocidades publicadas (com Potência em 100%).
