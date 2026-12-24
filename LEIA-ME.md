# Drone VR (Quest 2)

## O que funciona com cada drone
| Drone | Imagem no Quest | Controle pelo app |
|---|---|---|
| DJI/Ryze Tello | sim | sim |
| Pixhawk/ArduPilot com telemetria Wi-Fi (UDP 14550) | se a câmera der MJPEG ou WebRTC | sim |
| Genérico Wi-Fi (câmera MJPEG) | sim, pela ponte | ainda não (precisa de driver do modelo) |
| Genérico Wi-Fi com protocolo fechado ou só RTSP | não direto | não |
| DJI de consumo (Mini, Air, Mavic...) | só se o DJI Fly/GO oferecer live RTMP e um servidor converter para WebRTC (não incluído) | não |
| FPV analógico | se o Quest listar o receptor USB (não garantido) | não, use o rádio |

## No Linux
    cd ~/Documentos/Codigos_Quest
    python3 ponte.py

Só para treinar no computador, basta abrir o index.html no navegador.
O simulador é aproximado: ajuda nos reflexos, mas não reproduz o voo exato de cada modelo.

## Instalação no celular (Termux)
    pkg install python openssl-tool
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
