#!/usr/bin/env python3
"""Ponte Drone VR (Termux / PC). Só biblioteca padrão; certificado via openssl.
Uso:  python ponte.py            (HTTPS na porta 8443)
      python ponte.py --http     (sem TLS, só para teste local)"""
import asyncio, base64, hashlib, ipaddress, json, os, secrets, socket, ssl, struct, subprocess, sys, time
from urllib.parse import urlsplit, parse_qs

AQUI = os.path.dirname(os.path.abspath(__file__))
PORTA = 8443
TELLO_IP = os.environ.get("TELLO_IP", "192.168.10.1")
PIN = os.environ.get("PIN") or f"{secrets.randbelow(10**6):06d}"


def clamp(v):
    try:
        v = float(v)
    except (TypeError, ValueError):
        return 0.0
    return max(-1.0, min(1.0, v)) if v == v else 0.0


class UDP(asyncio.DatagramProtocol):
    def __init__(self, cb): self.cb = cb
    def datagram_received(self, data, addr): self.cb(data, addr)


async def udp(cb, porta):
    t, _ = await asyncio.get_running_loop().create_datagram_endpoint(
        lambda: UDP(cb), local_addr=("0.0.0.0", porta))
    return t


# ---------------------------------------------------------------- Tello
class Tello:
    nome = "tello"

    def __init__(self, cli):
        self.cli, self.socks, self.voando = cli, [], False
        self.buf, self.params, self.visto = bytearray(), b"", 0.0

    async def abrir(self):
        self.cmd = await udp(self._resposta, 8889); self.socks.append(self.cmd)
        self.socks.append(await udp(self._estado, 8890))
        self.socks.append(await udp(self._video, 11111))
        self.enviar("command")
        await asyncio.sleep(0.5)
        self.enviar("streamon")

    def enviar(self, texto):
        self.cmd.sendto(texto.encode(), (TELLO_IP, 8889))

    def _resposta(self, d, a):
        if a[0] != TELLO_IP: return
        self.visto = time.monotonic()
        self.cli.json({"t": "info", "msg": "Tello: " + d.decode("ascii", "replace").strip()})

    def _estado(self, d, a):
        if a[0] != TELLO_IP: return
        self.visto = time.monotonic()
        kv = dict(p.split(":", 1) for p in d.decode("ascii", "replace").split(";") if ":" in p)
        self.cli.tele = {"bat": kv.get("bat"), "alt": kv.get("h"), "temp": kv.get("temph")}

    def _video(self, d, a):
        if a[0] != TELLO_IP: return
        self.buf += d
        if len(self.buf) > 2_000_000: self.buf.clear()
        if len(d) == 1460: return            # quadro ainda incompleto
        q, self.buf = bytes(self.buf), bytearray()
        tipos = {q[i + 3] & 0x1F for i in range(len(q) - 3) if q[i:i + 3] == b"\x00\x00\x01"}
        if not tipos & {1, 5}:               # só SPS/PPS: guarda para o próximo quadro
            self.params = (self.params + q)[-512:]
            return
        q, self.params = self.params + q, b""
        self.cli.video(q, 5 in tipos)

    def rc(self, r, p, th, y):
        self.enviar("rc %d %d %d %d" % (r * 100, p * 100, th * 100, y * 100))

    def acao(self, a):
        if a == "takeoff": self.voando = True; self.enviar("takeoff")
        elif a == "land": self.voando = False; self.enviar("land")
        elif a == "emergency": self.voando = False; self.enviar("emergency")
        else: self.cli.json({"t": "info", "msg": "Tello não tem essa função"})

    def tick(self, n):
        if n % 50 == 0: self.enviar("command")

    def fechar(self):
        if self.socks:
            if self.voando: self.enviar("land")
            self.enviar("streamoff")
        for s in self.socks: s.close()


# ---------------------------------------------------------------- MAVLink
CRC_EXTRA = {0: 50, 69: 243, 76: 152}
MODOS_SEGUROS = {2: "AltHold", 5: "Loiter", 16: "PosHold"}


def x25(dados):
    crc = 0xFFFF
    for b in dados:
        t = b ^ (crc & 0xFF); t = (t ^ (t << 4)) & 0xFF
        crc = ((crc >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4)) & 0xFFFF
    return crc


class Mavlink:
    nome = "mavlink"

    def __init__(self, cli):
        self.cli, self.sock, self.addr, self.seq = cli, None, None, 0
        self.sys = 1; self.armado = False; self.modo = None; self.ap = None
        self.eixos = (0, 0, 0, 0); self.armei = False; self.acel_baixo = 0.0

    async def abrir(self):
        self.sock = await udp(self._rx, 14550)

    def _rx(self, d, a):
        if self.addr and a[0] != self.addr[0]: return
        i = 0
        while i + 8 <= len(d):
            if d[i] == 0xFD:      # v2
                n = d[i + 1]; fim = i + 12 + n + (13 if d[i + 2] & 1 else 0)
                sysid, comp, mid, ini = d[i + 5], d[i + 6], int.from_bytes(d[i + 7:i + 10], "little"), i + 10
            elif d[i] == 0xFE:    # v1
                n = d[i + 1]; fim = i + 8 + n
                sysid, comp, mid, ini = d[i + 3], d[i + 4], d[i + 5], i + 6
            else:
                i += 1; continue
            p = d[ini:ini + n].ljust(40, b"\x00"); i = fim
            if mid == 0 and comp == 1:
                self.addr, self.sys = a, sysid
                self.modo = struct.unpack_from("<I", p)[0]; self.ap = p[5]
                self.armado = bool(p[6] & 128)
                self.cli.tele["modo"] = MODOS_SEGUROS.get(self.modo, self.modo)
                self.cli.tele["armado"] = self.armado
            elif mid == 1:
                bat = struct.unpack_from("<b", p, 30)[0]
                if bat >= 0: self.cli.tele["bat"] = bat
            elif mid == 33:
                self.cli.tele["alt"] = struct.unpack_from("<i", p, 16)[0] // 10

    def pacote(self, mid, payload):
        h = bytes([len(payload), self.seq & 255, 255, 190, mid]); self.seq += 1
        return b"\xfe" + h + payload + struct.pack("<H", x25(h + payload + bytes([CRC_EXTRA[mid]])))

    def mandar(self, mid, payload):
        if self.addr: self.sock.sendto(self.pacote(mid, payload), self.addr)

    def comando(self, c, p1=0.0, p2=0.0):
        self.mandar(76, struct.pack("<7fHBBB", p1, p2, 0, 0, 0, 0, 0, c, self.sys, 1, 0))

    def manual(self):
        r, p, th, y = self.eixos
        z = 0 if time.monotonic() < self.acel_baixo else int(500 + th * 500)
        self.mandar(69, struct.pack("<hhhhHB", int(p * 1000), int(r * 1000), z, int(y * 1000), 0, self.sys))

    def rc(self, r, p, th, y):
        self.eixos = (r, p, th, y)

    def acao(self, a):
        if not self.addr:
            return self.cli.json({"t": "info", "msg": "Sem heartbeat MAVLink"})
        if a in ("takeoff", "arm"):
            if self.ap != 3 or self.modo not in MODOS_SEGUROS:
                return self.cli.json({"t": "info", "msg": "Armar só com ArduCopter em AltHold, Loiter ou PosHold"})
            self.acel_baixo = time.monotonic() + 1.0; self.armei = True
            asyncio.get_running_loop().call_later(0.5, self.comando, 400, 1.0)
        elif a == "land": self.comando(21)
        elif a == "rtl": self.comando(20)
        elif a == "disarm": self.comando(400, 0.0)
        elif a == "emergency": self.comando(400, 0.0, 21196.0)

    def tick(self, n):
        if n % 10 == 0:
            self.mandar(0, struct.pack("<IBBBBB", 0, 6, 8, 0, 4, 3))
        if self.armei: self.manual()

    def fechar(self):
        if self.sock:
            if self.armei and self.armado: self.comando(21)
            self.sock.close()


# ---------------------------------------------------------------- drones Wi-Fi de brinquedo
# Protocolos adaptados do projeto turbodrone, Copyright 2025 Marshall Richards,
# https://github.com/marshallrichards/turbodrone (Apache-2.0, ver LICENCA-turbodrone.txt).
# Código reescrito para esta ponte; ainda não testado em aparelho real.
def eixo(v, lo=0, hi=255):
    return int(round(128 + v * ((hi - 128) if v >= 0 else (128 - lo))))


def xor(d):
    r = 0
    for b in d:
        r ^= b
    return r


class Mudo:
    def video(self, *a): pass
    def json(self, *a): pass


class Brinquedo:
    """Base: envia os sticks em taxa fixa. 'um_botao': decolar e pousar usam o mesmo bit."""
    taxa, um_botao = 20, False

    def __init__(self, cli):
        self.cli, self.socks, self.tarefas = cli, [], []
        self.eixos, self.voando = (0, 0, 0, 0), False
        self.pedido, self.urgente, self.descida = None, 0, None

    async def abrir(self):
        self.cmd = await self.socket(self.rx, 0)
        await self.iniciar()
        self.tarefas.append(asyncio.create_task(self.laco()))

    async def socket(self, cb, porta):
        ip = self.ip
        t = await udp(lambda d, a: cb(d) if a[0] == ip else None, porta)
        self.socks.append(t)
        return t

    async def iniciar(self): pass
    def rx(self, d): pass

    def envia(self, dados, porta, sock=None):
        (sock or self.cmd).sendto(dados, (self.ip, porta))

    async def laco(self):
        n = 0
        while True:
            self.enviar_sticks()
            self.periodico(n); n += 1
            await asyncio.sleep(1 / self.taxa)

    def periodico(self, n): pass

    def enviar_sticks(self):
        a, self.pedido = self.pedido, None
        if self.urgente:                 # emergência vai repetida: UDP pode perder pacote
            a, self.urgente = "emergency", self.urgente - 1
        self.envia(self.pacote(a), self.porta)

    def rc(self, r, p, th, y):
        self.eixos = (r, p, th, y)

    def acao(self, a):
        if a == "emergency":
            self.voando, self.urgente = False, 10
        elif a == "takeoff" and not self.voando:
            self.voando, self.pedido = True, a
        elif a == "land" and (self.voando or not self.um_botao):
            self.voando, self.pedido = False, a
        elif a in ("takeoff", "land"):
            return self.cli.json({"t": "info", "msg": "Já está nesse estado. Se o drone discordar, use a emergência."})
        else:
            return self.cli.json({"t": "info", "msg": "Este drone não tem essa função"})
        self.enviar_sticks()

    def tick(self, n): pass

    def fechar(self):
        if not self.socks:
            return self.encerrar()
        self.eixos = (0, 0, 0, 0)
        if self.voando and self.um_botao:
            # Sem ninguém olhando, alternar decolar/pousar poderia fazer o drone subir.
            # Em vez disso, baixa o acelerador por alguns segundos.
            self.cli = Mudo()
            self.descida = asyncio.create_task(self.descer())
            return
        if self.voando: self.acao("land")
        self.encerrar()

    async def descer(self):
        self.eixos = (0, 0, -0.6, 0)
        await asyncio.sleep(6)
        self.eixos, self.voando = (0, 0, 0, 0), False
        self.encerrar()

    def encerrar(self):
        for t in self.tarefas: t.cancel()
        if self.socks: self.ao_fechar()
        for s in self.socks: s.close()

    def ao_fechar(self): pass


class S2x(Brinquedo):
    """App com.vison.macrochip (HiTurbo S20, Loiley S29 e clones)."""
    nome, ip, porta, um_botao = "s2x", "172.16.10.1", 8080, True

    async def iniciar(self):
        self.video = await self.socket(self.rx_video, 8888)
        self.quadro, self.partes = None, {}

    def periodico(self, n):
        if n % (self.taxa * 2) == 0:      # pede o vídeo a cada 2 s
            self.envia(b"\x08" + socket.inet_aton(meu_ip()), self.porta)

    def pacote(self, a):
        r, p, th, y = self.eixos
        k = bytearray(20)
        k[0:2] = b"\x66\x14"
        k[2:6] = bytes([eixo(r), eixo(p), eixo(th), eixo(y)])
        k[6] = {"takeoff": 1, "land": 1, "emergency": 2}.get(a, 0)
        k[7] = 0x0A
        k[18], k[19] = xor(k[2:18]), 0x99
        return bytes(k)

    def rx_video(self, d):
        if len(d) <= 8 or d[:2] != b"\x40\x40" or int.from_bytes(d[6:8], "little") != len(d):
            return
        qid, total, parte = d[2:4], d[4], d[5]
        if not 0 < total <= 100 or parte >= total: return
        if qid != self.quadro:
            self.quadro, self.partes = qid, {}
        self.partes[parte] = d[8:-2] if d.endswith(b"##") else d[8:]
        if len(self.partes) == total:
            j = b"".join(self.partes[i] for i in range(total))
            self.partes = {}
            i, f = j.find(b"\xff\xd8"), j.rfind(b"\xff\xd9")
            if 0 <= i < f: self.cli.video(j[i:f + 2], True)


# Cabeçalho JPEG que o drone "WiFi UAV" não envia (640x360, 4:4:4)
QT_Y = bytes([16,11,10,16,24,40,51,61,12,12,14,19,26,58,60,55,14,13,16,24,40,57,69,56,14,17,22,29,51,87,80,62,
              18,22,37,56,68,109,103,77,24,35,55,64,81,104,113,92,49,64,78,87,103,121,120,101,72,92,95,98,112,100,103,99])
QT_C = bytes([17,18,24,47,99,99,99,99,18,21,26,66,99,99,99,99,24,26,56,99,99,99,99,99,47,66,99,99,99,99,99,99]) + bytes([99]) * 32


def cabecalho_jpeg(w=640, h=360):
    return (b"\xff\xd8\xff\xdb\x00\x43\x00" + QT_Y + b"\xff\xdb\x00\x43\x01" + QT_C +
            b"\xff\xc0\x00\x11\x08" + struct.pack(">HH", h, w) + b"\x03\x01\x11\x00\x02\x11\x01\x03\x11\x01" +
            b"\xff\xda\x00\x0c\x03\x01\x00\x02\x11\x03\x11\x00\x3f\x00")


NEUTRO = b"\x66\x14\x80\x80\x80\x80\x00\x02" + bytes(10) + b"\x02\x99"


def vaga(seq, estado, mapa=b""):
    return struct.pack("<QII", seq, estado, 16 + len(mapa)) + mapa


def pedido_quadro(seq, vagas, comando=NEUTRO):
    k = bytearray(b"\xef\x02\x00\x00\x02\x02\x00\x01" + bytes([len(vagas)]) + bytes(3))
    k += struct.pack("<IH", seq, len(comando)) + comando.ljust(64, b"\x00") + b"\x32\x4b\x14\x2d\x00\x00"
    k += b"".join(vagas)
    struct.pack_into("<H", k, 2, len(k))
    return bytes(k)


class WifiUav(Brinquedo):
    """App "WiFi UAV" (E58, LH-X20, K417, V88, D16 e outros)."""
    nome, ip, porta, taxa, um_botao = "uav", "192.168.169.1", 8800, 50, True

    async def iniciar(self):
        self.n, self.partes, self.atual, self.total = 0, {}, None, 0
        self.ultimo, self.feito = 0.0, 0

    def pacote(self, a):
        r, p, th, y = self.eixos
        c = [eixo(r), eixo(p), eixo(th), eixo(y), {"takeoff": 1, "land": 1, "emergency": 2}.get(a, 0), 2]
        n, self.n = self.n, self.n + 1
        c1, c2, c3 = [struct.pack("<H", (n + i) & 0xFFFF) for i in range(3)]
        return (bytes.fromhex("ef027c000202000102000000") + c1 + bytes.fromhex("000014006614") +
                bytes(c) + bytes(10) + bytes([xor(c)]) + b"\x99" + bytes(44) + bytes.fromhex("324b142d0000") +
                c2 + bytes.fromhex("000000000000010000001400 0000ffffffff".replace(" ", "")) +
                c3 + bytes.fromhex("0000000000000300000010000000"))

    def pedir(self, seq):
        self.ultimo = time.monotonic()
        # o pedido de vídeo também leva um comando: tem de ser o atual, não os sticks no centro
        r, p, th, y = self.eixos
        c = [eixo(r), eixo(p), eixo(th), eixo(y), 0, 2]
        k = b"\x66\x14" + bytes(c) + bytes(10) + bytes([xor(c)]) + b"\x99"
        a = pedido_quadro(seq, [], k)
        b = pedido_quadro(seq, [vaga(seq, 1, b"\xff" * 4), vaga(seq, 3)], k)
        self.envia(a, self.porta); self.envia(b, self.porta)

    def periodico(self, n):
        espera = 0.2 if self.atual is None else 0.08
        if time.monotonic() - self.ultimo > espera:
            if self.atual is None: self.envia(b"\xef\x00\x04\x00", self.porta)
            self.pedir(self.feito)

    def rx(self, d):
        if len(d) <= 56 or d[:2] != b"\x93\x01": return
        if int.from_bytes(d[2:4], "little") == len(d) and int.from_bytes(d[36:40], "little"):
            qid = int.from_bytes(d[8:16], "little")
            parte, total = struct.unpack_from("<II", d, 32)
        else:
            qid = int.from_bytes(d[16:18], "little")
            parte = int.from_bytes(d[32:34], "little")
            total = parte + 1 if d[2] != 0x38 else 0
        if total > 1000 or parte > 1000: return
        if qid != self.atual:
            self.atual, self.partes, self.total = qid, {}, 0
        self.partes[parte] = d[56:]
        self.total = total or self.total
        if self.total and all(i in self.partes for i in range(self.total)):
            j = b"".join(self.partes[i] for i in range(self.total))
            self.partes, self.total, self.feito = {}, 0, qid
            self.cli.video(cabecalho_jpeg() + j + b"\xff\xd9", True)
            self.pedir(qid)


class KyUfo(Brinquedo):
    """Apps RC UFO / KY UFO (E88 Pro e similares). Vídeo RTSP convertido pelo ffmpeg."""
    nome, ip, porta = "kyufo", "192.168.1.1", 7099
    gl = False

    @property
    def um_botao(self): return self.gl

    async def iniciar(self):
        self.tarefas.append(asyncio.create_task(self.ver()))

    def rx(self, d):
        if d and (90 <= d[0] <= 101 or d[0] in (82, 85, 103, 105)): self.gl = True

    def periodico(self, n):
        if n % self.taxa == 0: self.envia(b"\x01\x01", self.porta)

    def pacote(self, a):
        r, p, th, y = self.eixos
        e = [eixo(v, 50, 200) for v in (r, p, th, y)]
        if not self.gl:
            f = {"takeoff": 1, "land": 2, "emergency": 4}.get(a, 0)
            return bytes([3, 0x66] + e + [f, xor(e + [f]), 0x99])
        f = {"takeoff": 1, "land": 1, "emergency": 2}.get(a, 0)
        k = bytearray(20)
        k[0:2] = b"\x66\x14"
        k[2:8] = bytes(e + [f, 0])
        k[18], k[19] = xor(k[2:8]), 0x99
        return b"\x03" + bytes(k)

    async def ver(self):
        try:
            p = await asyncio.create_subprocess_exec(
                "ffmpeg", "-loglevel", "quiet", "-fflags", "nobuffer", "-rtsp_transport", "udp",
                "-i", f"rtsp://{self.ip}:7070/webcam", "-an", "-r", "20", "-vf", "scale=640:-2",
                "-q:v", "6", "-f", "mjpeg", "-", stdout=asyncio.subprocess.PIPE)
        except FileNotFoundError:
            return self.cli.json({"t": "info", "msg": "Sem vídeo: instale o ffmpeg na ponte"})
        b = b""
        try:
            while True:
                d = await p.stdout.read(32768)
                if not d: break
                b += d
                while True:
                    i = b.find(b"\xff\xd8"); f = b.find(b"\xff\xd9", i + 2)
                    if i < 0 or f < 0: break
                    self.cli.video(b[i:f + 2], True); b = b[f + 2:]
                if len(b) > 2_000_000: b = b""
        finally:
            if p.returncode is None: p.kill()

    def ao_fechar(self):
        self.envia(b"\x08\x01", self.porta)


class WifiCam(Brinquedo):
    """App WIFI_CAM (parte dos E88 / E58)."""
    nome, ip, porta = "wificam", "192.168.4.153", 8090
    tipo = 0

    @property
    def um_botao(self): return self.tipo == 2

    async def iniciar(self):
        self.video = await self.socket(self.rx_video, 0)
        self.qid, self.indice, self.buf = None, 0, bytearray()

    def periodico(self, n):
        if n % (self.taxa * 2) == 0: self.envia(b"\x42\x76", 8080, self.video)

    def pacote(self, a):
        def certo(v): return (v + 1) & 255 if v in (0x66, 0x99) else v
        r, p, th, y = self.eixos
        e = [certo(eixo(v)) for v in (r, p, th, y)]
        if self.tipo != 2:
            f = {"takeoff": 1, "land": 2, "emergency": 4}.get(a, 0)
            return bytes([0x66] + e + [f, certo(xor(e + [f])), 0x99])
        k = bytearray(20)
        k[0:2] = b"\x66\x14"
        k[2:8] = bytes(e + [{"takeoff": 1, "land": 1, "emergency": 2}.get(a, 0), 0])
        k[18], k[19] = certo(xor(k[2:18])), 0x99
        return bytes(k)

    def rx_video(self, d):
        if len(d) == 8 and d[0] == 0x55 and d[7] == 0x99:
            self.tipo = d[2]; return
        if len(d) < 8: return
        if d[0] != self.qid: self.qid, self.indice, self.buf = d[0], 0, bytearray()
        trecho = d[8:]; self.buf += trecho
        if len(self.buf) > 2_000_000: self.buf.clear()
        if d[1] == 1 and d[2] and self.indice + 1 == d[2]:
            f = trecho.find(b"\xff\xd9")
            j = bytes(self.buf[:self.indice * 0x5B8 + f + 2])
            if f >= 0 and j[:2] == b"\xff\xd8": self.cli.video(j, True)
            self.qid, self.indice, self.buf = None, 0, bytearray()
        else:
            self.indice += 1

    def ao_fechar(self):
        self.envia(b"\x42\x77", 8080, self.video)


DRIVERS = {"tello": Tello, "mavlink": Mavlink, "s2x": S2x, "uav": WifiUav, "kyufo": KyUfo, "wificam": WifiCam}


# ---------------------------------------------------------------- busca
def meu_ip():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("192.168.255.255", 9)); return s.getsockname()[0]
    except OSError:
        return "127.0.0.1"
    finally:
        s.close()


async def porta_aberta(ip, porta):
    try:
        _, w = await asyncio.wait_for(asyncio.open_connection(ip, porta), 0.7)
        w.close(); return True
    except (OSError, asyncio.TimeoutError):
        return False


async def buscar(ocupado):
    achados = []
    # Tello
    if ocupado != "tello":
        ok = []
        try:
            t = await udp(lambda d, a: ok.append(a) if a[0] == TELLO_IP else None, 8889)
            t.sendto(b"command", (TELLO_IP, 8889)); await asyncio.sleep(1.2); t.close()
        except OSError: pass
        if ok: achados.append({"tipo": "tello", "nome": "DJI/Ryze Tello", "ip": TELLO_IP})
    # MAVLink (ArduPilot / PX4)
    if ocupado != "mavlink":
        hb = []
        try:
            t = await udp(lambda d, a: hb.append(a[0]) if d[:1] in (b"\xfd", b"\xfe") else None, 14550)
            await asyncio.sleep(1.5); t.close()
        except OSError: pass
        if hb: achados.append({"tipo": "mavlink", "nome": "MAVLink (Pixhawk/ArduPilot)", "ip": hb[0]})
    # drones de brinquedo: reconhecidos pela faixa de IP da rede do próprio drone
    base = meu_ip().rsplit(".", 1)[0]
    for cls in (S2x, WifiUav, KyUfo, WifiCam):
        if base == cls.ip.rsplit(".", 1)[0] and (cls is not KyUfo or await porta_aberta(cls.ip, 7070)):
            achados.append({"tipo": cls.nome, "nome": "provável: " + cls.__doc__.split(".")[0], "ip": cls.ip})
    # câmeras no gateway provável
    if base != "127.0.0":
        for ip in (base + ".1", TELLO_IP if base == "192.168.10" else base + ".254"):
            portas = (80, 81, 554, 7070, 8080, 8554, 8888)
            res = await asyncio.gather(*[porta_aberta(ip, p) for p in portas])
            for p, ok in zip(portas, res):
                if ok: achados.append({"tipo": "porta", "nome": f"porta {p} aberta", "ip": ip, "porta": p})
    return achados


# ---------------------------------------------------------------- servidor
class Cliente:
    def __init__(self, r, w):
        self.r, self.w, self.drv, self.tele = r, w, None, {}
        self.ultimo_rc, self.parado, self.precisa_key = 0.0, True, True

    def frame(self, op, d):
        if self.w.is_closing(): return
        n = len(d)
        if n < 126: h = bytes([0x80 | op, n])
        elif n < 65536: h = bytes([0x80 | op, 126]) + struct.pack(">H", n)
        else: h = bytes([0x80 | op, 127]) + struct.pack(">Q", n)
        self.w.write(h + d)

    def json(self, o): self.frame(1, json.dumps(o).encode())

    def video(self, q, key):
        if self.w.transport.get_write_buffer_size() > 600_000:
            self.precisa_key = True; return     # descarta para não atrasar
        if self.precisa_key and not key: return
        self.precisa_key = False
        self.frame(2, q)

    async def ler(self):
        h = await self.r.readexactly(2)
        op, n = h[0] & 15, h[1] & 127
        if not h[1] & 128: raise ConnectionError("sem máscara")
        if n == 126: n = struct.unpack(">H", await self.r.readexactly(2))[0]
        elif n == 127: n = struct.unpack(">Q", await self.r.readexactly(8))[0]
        if n > 65536: raise ConnectionError("grande demais")
        m = await self.r.readexactly(4)
        d = await self.r.readexactly(n)
        return op, bytes(b ^ m[i % 4] for i, b in enumerate(d))

    async def relogio(self):
        n = 0
        while not self.w.is_closing():
            await asyncio.sleep(0.1); n += 1
            if self.drv:
                if not self.parado and time.monotonic() - self.ultimo_rc > 0.5:
                    self.drv.rc(0, 0, 0, 0); self.parado = True   # perdeu o Quest: paira
                self.drv.tick(n)
                if n % 5 == 0: self.json({"t": "tele", **self.tele})

    def soltar(self):
        if self.drv: self.drv.rc(0, 0, 0, 0); self.drv.fechar(); self.drv = None

    async def tratar(self, m):
        t = m.get("t")
        if t == "rc" and self.drv:
            v = [clamp(m.get(k)) for k in ("r", "p", "th", "y")]
            self.ultimo_rc, self.parado = time.monotonic(), not any(v)
            self.drv.rc(*v)
        elif t == "connect":
            self.soltar(); self.tele = {}; self.precisa_key = True
            cls = DRIVERS.get(m.get("driver"))
            if not cls: return
            self.drv = cls(self)
            try:
                await self.drv.abrir()
                self.json({"t": "info", "msg": "Driver " + cls.nome + " ativo"})
            except OSError as e:
                self.soltar(); self.json({"t": "info", "msg": f"Falha ao abrir driver: {e}"})
        elif t in ("takeoff", "land", "emergency", "rtl", "arm", "disarm") and self.drv:
            self.drv.acao(t)
        elif t == "scan":
            self.json({"t": "info", "msg": "Procurando drone..."})
            self.json({"t": "scan", "itens": await buscar(self.drv.nome if self.drv else None)})


atual = None


def resposta(w, status, tipo, corpo=b""):
    w.write((f"HTTP/1.1 {status}\r\nContent-Type: {tipo}\r\nContent-Length: {len(corpo)}\r\n"
             "Cache-Control: no-store\r\nConnection: close\r\n\r\n").encode() + corpo)


async def proxy(w, url):
    """Repassa um vídeo HTTP (MJPEG) de um aparelho da rede local."""
    u = urlsplit(url)
    try:
        ip = socket.gethostbyname(u.hostname or "")
        a = ipaddress.ip_address(ip)
        if u.scheme != "http" or not a.is_private or a.is_loopback: raise ValueError
        r2, w2 = await asyncio.wait_for(asyncio.open_connection(ip, u.port or 80), 4)
    except (OSError, ValueError, asyncio.TimeoutError):
        return resposta(w, "400 Bad Request", "text/plain", b"endereco recusado")
    alvo = (u.path or "/") + ("?" + u.query if u.query else "")
    w2.write(f"GET {alvo} HTTP/1.0\r\nHost: {u.netloc}\r\n\r\n".encode())
    try:
        while True:
            d = await asyncio.wait_for(r2.read(32768), 10)
            if not d or w.is_closing(): break
            w.write(d); await w.drain()
    finally:
        w2.close()


async def atender(r, w):
    global atual
    try:
        cab = (await asyncio.wait_for(r.readuntil(b"\r\n\r\n"), 10)).decode("latin1")
        linhas = cab.split("\r\n")
        _, alvo, _ = linhas[0].split(" ", 2)
        h = {k.lower(): v.strip() for k, v in (l.split(":", 1) for l in linhas[1:] if ":" in l)}
        u = urlsplit(alvo); q = parse_qs(u.query)
        ok = secrets.compare_digest(q.get("pin", [""])[0].encode(), PIN.encode())
        if u.path in ("/", "/index.html"):
            with open(os.path.join(AQUI, "index.html"), "rb") as f:
                resposta(w, "200 OK", "text/html; charset=utf-8", f.read())
        elif u.path in ("/ws", "/video") and not ok:
            await asyncio.sleep(1.5)
            resposta(w, "403 Forbidden", "text/plain", b"PIN errado")
        elif u.path == "/video":
            await proxy(w, q.get("url", [""])[0])
        elif u.path == "/ws" and "sec-websocket-key" in h:
            if h.get("origin") and urlsplit(h["origin"]).netloc != h.get("host"):
                return resposta(w, "403 Forbidden", "text/plain", b"origem recusada")
            acc = base64.b64encode(hashlib.sha1((h["sec-websocket-key"] +
                  "258EAFA5-E914-47DA-95CA-C5AB0DC85B11").encode()).digest()).decode()
            w.write(("HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\n"
                     f"Connection: Upgrade\r\nSec-WebSocket-Accept: {acc}\r\n\r\n").encode())
            if atual: atual.soltar(); atual.w.close()
            cli = atual = Cliente(r, w)
            tarefa = asyncio.create_task(cli.relogio())
            try:
                while True:
                    op, d = await cli.ler()
                    if op == 8: break
                    if op == 9: cli.frame(10, d)
                    if op == 1:
                        try: m = json.loads(d)
                        except ValueError: continue
                        if isinstance(m, dict): await cli.tratar(m)
            finally:
                tarefa.cancel(); cli.soltar()
                if atual is cli: atual = None
        else:
            resposta(w, "404 Not Found", "text/plain", b"nada aqui")
        await w.drain()
    except (OSError, ValueError, asyncio.IncompleteReadError, asyncio.TimeoutError, asyncio.LimitOverrunError):
        pass
    finally:
        w.close()


def certificado():
    c, k = os.path.join(AQUI, "cert.pem"), os.path.join(AQUI, "chave.pem")
    if not (os.path.exists(c) and os.path.exists(k)):
        subprocess.run(["openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes", "-days", "825",
                        "-subj", "/CN=ponte-drone", "-keyout", k, "-out", c], check=True,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER); ctx.load_cert_chain(c, k)
    return ctx


async def main():
    tls = "--http" not in sys.argv
    s = await asyncio.start_server(atender, "0.0.0.0", PORTA, ssl=certificado() if tls else None)
    print(f"\n  No navegador do Quest abra:  {'https' if tls else 'http'}://{meu_ip()}:{PORTA}\n  PIN: {PIN}\n", flush=True)
    async with s:
        await s.serve_forever()


if __name__ == "__main__":
    try: asyncio.run(main())
    except KeyboardInterrupt: pass
