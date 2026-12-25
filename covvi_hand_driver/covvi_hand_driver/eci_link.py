"""Sessão ECI que percebe a queda da ligação e nunca espera para sempre.

A biblioteca da COVVI (eci 1.1.6) não põe prazo em nada: um comando dado com o
cabo fora fica no buffer TCP e só chega à mão quando o cabo volta, uma leitura
sem resposta trava o nó inteiro (com os Stop) e a conexão fechada pela caixa
vira um laço a 100 % de CPU. Aqui está só o que muda; o resto é da biblioteca.
"""
import logging
import socket
import time
from queue import Empty

from eci import CovviInterface
from eci.interfaces.messages import UserGripResMsg, to_msg_cls

SEM_CONFIRMACAO_MS = 1000   # envio que a caixa não confirma: a ligação caiu
RESPOSTA_S = 1.0            # leitura (Get*)
GRAVACAO_S = 30.0           # cada etapa da gravação de uma pega
LIGAR_S = 15.0              # da energia até a mão se apresentar
POSICAO_OMITIDA = 255       # padrão dos campos de SetDigitPosn.srv


class SemResposta(Exception):
    """A caixa ou a mão não respondeu no prazo."""


class LigacaoPerdida(Exception):
    """A conexão com a caixa ECI caiu."""


class EciLink(CovviInterface):

    queda = None            # motivo da queda, escrito pela thread de recepção

    def _control_data_loop_recv(self, host):
        try:
            if self._init_control_socket(host):
                return
            self._ctl_socket.setsockopt(
                socket.IPPROTO_TCP, socket.TCP_USER_TIMEOUT, SEM_CONFIRMACAO_MS)
        except OSError as exc:      # recusada ou sem rota: start() esperava para sempre
            self._exception = exc
            return
        while self.is_running and self.queda is None:
            try:
                dados = socket.socket.recv(self._ctl_socket, self._ctl_socket.RECV_LENGTH)
            except OSError as exc:
                if exc.errno is not None:       # sem errno são os 0,2 s sem mensagem
                    self.queda = f'{exc.strerror} (confira o cabo e a rede da caixa)'
                continue
            if not dados:
                self.queda = 'a caixa fechou a conexão'
                continue
            try:
                for msg in self._ctl_socket._process_bytes(dados):
                    self.n_control_packets += 1
                    self._message_dict.get(type(msg), self._process_message)(msg)
            except Exception as exc:
                logging.warning(f'mensagem da caixa ilegível, ignorada: {exc!r}')
        self._ctl_socket.close()

    def _get_message(self, cls):
        prazo = GRAVACAO_S if cls is UserGripResMsg else RESPOSTA_S
        try:
            return self._message_queues[cls].get(timeout=prazo)
        except Empty:
            raise SemResposta(f'{cls.__name__} não veio em {prazo:g} s') from None

    def _send_recv_RTR(self, msg_id):
        self._get_messages(to_msg_cls(msg_id))  # a resposta atrasada de outra leitura
        return super()._send_recv_RTR(msg_id)

    def setHandPowerOn(self):
        r = self._setHandPower(True)
        fim = time.monotonic() + LIGAR_S
        while not self.hand_powered_on:
            if self.queda:
                raise LigacaoPerdida(self.queda)
            if time.monotonic() > fim:
                raise SemResposta(f'a mão não ligou em {LIGAR_S:g} s: confira a '
                                  'alimentação e o cabo entre a caixa e a mão')
            time.sleep(self.HAND_POWERED_ON_TIMEOUT)
        # A da biblioteca deixa só a orientação e cala os outros fluxos.
        self.setRealtimeCfg(**vars(self.realtime_cfg))
        return r

    def resetRealtimeCfg(self):
        # A da biblioteca troca os callbacks por "não faz nada", e os tópicos
        # ficavam mudos até reiniciar o driver.
        callbacks = dict(self._callback_dict)
        super().resetRealtimeCfg()
        self._callback_dict.update(callbacks)

    def setDigitPosn(self, speed, **dedos):
        # O campo do .srv é uint8; na biblioteca, "não mexer neste dedo" é -1.
        return super().setDigitPosn(speed, **{
            d: -1 if p == POSICAO_OMITIDA else p for d, p in dedos.items()})

    def setCurrentGrip(self, grip_id):
        if not grip_id:             # a biblioteca manda à mão e só depois recusa
            raise ValueError('pega 0 não existe')
        return super().setCurrentGrip(grip_id)
