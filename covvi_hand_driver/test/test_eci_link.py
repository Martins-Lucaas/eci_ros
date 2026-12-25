"""O driver contra uma caixa ECI falsa em 127.0.0.113 (nada sai da máquina)."""
import socket
import threading
import time

import pytest

pytest.importorskip('eci')
rclpy = pytest.importorskip('rclpy')
pytest.importorskip('covvi_interfaces')

from covvi_interfaces.srv import GetDigitPosn, SetDigitPosn
from eci import Command, CommandCode, CurrentGripID, NetDevice, Speed
import eci.interfaces.control.base_control_interface as base
from eci.messages import (
    DeviceInfoMsg, DigitPosnAllMsg, DigitPosnSetMsg, DigitTouchAllMsg, HandPowerMsg,
    OrientationMsg, RealtimeCfgMsg)

from covvi_hand_driver import eci_link
from covvi_hand_driver.covvi_server_node import CovviServerNode
from covvi_hand_driver.eci_link import EciLink, LigacaoPerdida, SemResposta

IP = '127.0.0.113'
RES = Command(CommandCode.RES)
# bytes 2 a 4 do cabeçalho: comando e mensagem
LIGA = HandPowerMsg().pack()[2:5]
POSN_ALL = DigitPosnAllMsg(cmd_type=Command(CommandCode.RTR)).pack()[2:5]
POSN = DigitPosnSetMsg().pack()[2:5]
CFG = RealtimeCfgMsg().pack()[2:5]


class Caixa:
    """Aceita uma conexão, guarda o que recebe e responde como a caixa."""

    def __init__(self):
        self.recebido, self.conn, self.responde, self.acende = [], None, True, True
        self.escuta = socket.socket()
        self.escuta.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.escuta.bind((IP, 4267))
        self.escuta.listen(1)
        threading.Thread(target=self._laco, daemon=True).start()

    def _laco(self):
        try:
            self.conn, self.par = self.escuta.accept()
            buf = b''
            while dados := self.conn.recv(4096):
                buf += dados
                while len(buf) >= 6 and len(buf) >= 6 + (buf[5] & 15):
                    n = 6 + (buf[5] & 15)
                    self._trata(buf[:n])
                    buf = buf[n:]
        except OSError:
            pass

    def _trata(self, quadro):
        self.recebido.append(quadro)
        id_ = quadro[2:5]
        if id_ == LIGA and quadro[6] & 1 and self.acende:
            self.manda(DeviceInfoMsg(device_id=NetDevice.D1, power_on=True, connected=True))
        if id_ == POSN_ALL and self.responde:
            self.manda(DigitPosnAllMsg(cmd_type=RES, index_pos=20))

    def manda(self, msg):
        self.conn.sendall(msg.pack())

    def fecha(self):
        for s in (self.conn, self.escuta):
            if s:
                try:
                    s.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass
                s.close()


def espera(cond, prazo=3.0):
    fim = time.monotonic() + prazo
    while not cond() and time.monotonic() < fim:
        time.sleep(0.01)
    return cond()


@pytest.fixture(autouse=True)
def sem_descoberta(monkeypatch):
    # a biblioteca procura caixas por broadcast na rede
    monkeypatch.setattr(base, 'is_existing_connection', lambda host: False)


@pytest.fixture
def caixa():
    c = Caixa()
    yield c
    c.fecha()


@pytest.fixture
def link(caixa):
    e = EciLink(IP)
    e.start()
    yield e
    e.stop()


def test_leitura_sem_resposta_tem_prazo(caixa, link):
    caixa.responde = False
    t = time.monotonic()
    with pytest.raises(SemResposta):
        link.getDigitPosn_all()
    assert time.monotonic() - t < 2.0
    # a resposta que chega tarde não vale pela próxima leitura
    caixa.manda(DigitPosnAllMsg(cmd_type=RES, index_pos=77))
    time.sleep(0.2)
    caixa.responde = True
    assert link.getDigitPosn_all().index_pos == 20


def test_comando_sem_confirmacao_derruba_a_conexao(link):
    # sem isto o comando fica no buffer e a mão o executa quando o cabo volta
    assert link._ctl_socket.getsockopt(
        socket.IPPROTO_TCP, socket.TCP_USER_TIMEOUT) == eci_link.SEM_CONFIRMACAO_MS


def test_caixa_fecha_a_conexao(caixa, link):
    assert link.queda is None
    caixa.fecha()
    assert espera(lambda: link.queda)
    assert espera(lambda: not link._control_data_thread_recv.is_alive())


def test_conexao_recusada_nao_espera_para_sempre():
    e = EciLink(IP)
    with pytest.raises(ConnectionRefusedError):
        e.start()


def test_mao_que_nao_acende(caixa, link, monkeypatch):
    monkeypatch.setattr(eci_link, 'LIGAR_S', 0.3)
    caixa.acende = False
    with pytest.raises(SemResposta):
        link.setHandPowerOn()


def test_ligar_a_mao_mantem_os_fluxos(caixa, link):
    link.setRealtimeCfg(digit_touch=True, digit_status=True)
    link.setHandPowerOn()
    assert link.realtime_cfg.digit_touch and link.realtime_cfg.digit_status
    assert espera(lambda: sum(q[2:5] == CFG for q in caixa.recebido) == 2)
    cfgs = [q for q in caixa.recebido if q[2:5] == CFG]
    assert cfgs[0] == cfgs[1]


def test_reset_nao_cala_os_topicos(link):
    vistos = []
    link.callbackDigitTouchAll = vistos.append
    link.resetRealtimeCfg()
    udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udp.sendto(DigitTouchAllMsg(thumb_touch=5).pack(), (link.local_host, link.local_port))
    assert espera(lambda: vistos)


def test_dedo_omitido_fica_onde_esta(caixa, link):
    r = link.setDigitPosn(speed=Speed(50), thumb=255, index=200, middle=0,
                          ring=255, little=255, rotate=255)
    assert (r.thumb, r.index, r.middle, r.ring) == (False, True, True, False)
    assert espera(lambda: caixa.recebido and caixa.recebido[-1][2:5] == POSN)


def test_pega_zero_nao_chega_a_mao(caixa, link):
    with pytest.raises(ValueError):
        link.setCurrentGrip(CurrentGripID(0))
    time.sleep(0.1)
    assert caixa.recebido == []


@pytest.fixture
def no(caixa):
    rclpy.init()
    n = CovviServerNode(host=IP, node_name='hand', namespace='/covvi')
    n.start_eci()
    yield n
    n.stop_eci()
    n.destroy_node()
    rclpy.shutdown()


def test_pedido_invalido_nao_derruba_o_no(no):
    req = GetDigitPosn.Request()
    req.digit.value = 6
    assert no.service_GetDigitPosn.callback(req, GetDigitPosn.Response()).result.uid == ''
    # e o seguinte funciona, sem mexer nos dedos omitidos
    req = SetDigitPosn.Request(index=200)
    r = no.service_SetDigitPosn.callback(req, SetDigitPosn.Response()).result
    assert r.index and not (r.thumb or r.middle or r.ring or r.little or r.rotate)


def test_no_encerra_quando_a_caixa_some(no, caixa):
    caixa.manda(OrientationMsg())
    rclpy.spin_once(no, timeout_sec=0.6)
    caixa.fecha()
    with pytest.raises(LigacaoPerdida):
        for _ in range(10):
            rclpy.spin_once(no, timeout_sec=0.6)
