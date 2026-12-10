#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
LTC2984 · Monitor de la prueba de radiación
===========================================

Interfaz gráfica para leer por UART las tramas del firmware
LTC2984_SANITY_PROTOCOL (NUCLEO-L476RG, USART2 a 115200 8N1) y vigilar el
estado de la prueba:

  TEMP|CYC:n|C0_CH4:t:0xFF|C1_CH4:t:0xFF|...|C1_CH20:t:0xFF
  SAN|CYC:n|RW:x|FLG:0x......|CH1:0x........|...|CH20:0x........|MASK:0x........
  SEU|CYC:n|CH1:n|...|CH20:n|MASK:n|RWFAIL:n

Qué hace:
  * Temperaturas de la referencia (chip #0) y de los 9 canales del DUT (chip #1),
    con el byte de fallo decodificado según la hoja de datos.
  * Mapa de la memoria de configuración del DUT (20 canales + máscara): valor
    leído, diferencia con la copia maestra, bits invertidos y campos decodificados.
  * Distingue un SEU nuevo de uno persistente (corrección omitida o fallida),
    detecta reinicios del micro, ciclos perdidos, tramas corruptas, fallos de
    reescritura, falta de datos (el firmware no tiene watchdog) y posibles
    pérdidas de comunicación SPI (casi todos los registros alterados a la vez).
  * Gráficos de temperatura y de SEU acumulados, registro de eventos,
    consola cruda, grabación en disco y reproducción de registros guardados.
  * Modo simulación para probar la interfaz sin la placa.

Requisitos: Python 3.8+, Tkinter, pyserial (puerto serie) y matplotlib (gráficos).
    pip install pyserial matplotlib

Uso:
    python3 ltc2984_monitor.py                    # elegir el puerto en la ventana
    python3 ltc2984_monitor.py --port /dev/ttyACM0
    python3 ltc2984_monitor.py --sim              # sin placa, datos simulados
    python3 ltc2984_monitor.py --replay archivo_raw.log
    python3 ltc2984_monitor.py --selftest         # prueba del parser sin ventana
"""
from __future__ import annotations

import argparse
import bisect
import collections
import csv
import datetime as dt
import math
import os
import queue
import random
import re
import sys
import threading
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

try:  # El puerto serie es opcional: sin pyserial funcionan simulación y reproducción
    import serial
    from serial.tools import list_ports
except ImportError:  # pragma: no cover
    serial = None
    list_ports = None


# =============================================================================
# Protocolo del firmware (debe coincidir con main.c)
# =============================================================================

NUM_CH = 20
CFG_RSENSE = 0xE80FA000          # CH2: resistencia de referencia de 1000 Ω
CFG_PT1000 = 0x78860000          # resto: PT-1000, 2 hilos, Rsense en CH2, 1 mA
MASK_MULTI = 0x000AAAA8          # conversión múltiple de CH4, CH6, ..., CH20
TEMP_INVALID = -999.0
FAULT_TIMEOUT = 0xFF             # marca del firmware: "no hubo conversión"

REG_NAMES = [f"CH{c}" for c in range(1, NUM_CH + 1)] + ["MASK"]
DUT_CHANNELS = list(range(4, NUM_CH + 1, 2))
TEMP_KEYS = ["C0_CH4"] + [f"C1_CH{c}" for c in DUT_CHANNELS]


def golden(reg: str) -> int:
    if reg == "MASK":
        return MASK_MULTI
    return CFG_RSENSE if reg == "CH2" else CFG_PT1000


def reg_addr(reg: str) -> int:
    return 0x0F4 if reg == "MASK" else 0x200 + 4 * (int(reg[2:]) - 1)


def reg_flag_bit(reg: str) -> int:
    return 20 if reg == "MASK" else int(reg[2:]) - 1


def flipped_bits(a: int, b: int) -> List[int]:
    x = (a ^ b) & 0xFFFFFFFF
    return [i for i in range(31, -1, -1) if (x >> i) & 1]


def temp_valid(t: float) -> bool:
    return t > TEMP_INVALID + 1 and not math.isnan(t)


# ---- Byte de fallo del resultado (bits 31:24, hoja de datos del LTC2984) ----

FAULT_BITS = [
    (7, "Fallo duro del sensor"),
    (6, "ADC fuera de rango (fallo duro)"),
    (5, "Fallo duro de la unión fría"),
    (4, "Fallo leve de la unión fría"),
    (3, "Sensor sobre rango"),
    (2, "Sensor bajo rango"),
    (1, "ADC fuera de rango"),
    (0, "Resultado válido"),
]


def classify_temp(t: float, fault: int) -> Tuple[str, str, List[str]]:
    """Devuelve (nivel, etiqueta corta, lista de bits activos)."""
    if fault == FAULT_TIMEOUT and not temp_valid(t):
        return "critical", "Sin conversión", ["El chip no terminó la conversión a tiempo (timeout)"]
    active = [name for bit, name in FAULT_BITS if (fault >> bit) & 1]
    if fault & 0xE0:
        return "critical", "Fallo duro", active
    if not fault & 0x01:
        return "serious", "No válido", active or ["Bit de válido en 0"]
    if fault & 0x0E:
        return "serious", "Descartado", active
    if fault & 0x10:
        return "warning", "Fallo leve", active
    return "good", "Válido", active


# ---- Decodificación de los registros de asignación de canal ----

SENSOR_TYPES = {
    0: "Sin asignar", 1: "Termopar J", 2: "Termopar K", 3: "Termopar E",
    4: "Termopar N", 5: "Termopar R", 6: "Termopar S", 7: "Termopar T",
    8: "Termopar B", 9: "Termopar personalizado", 10: "RTD PT-10",
    11: "RTD PT-50", 12: "RTD PT-100", 13: "RTD PT-200", 14: "RTD PT-500",
    15: "RTD PT-1000", 16: "RTD 1000 (α=0,00375)", 17: "RTD NI-120",
    18: "RTD personalizado", 19: "Termistor 2,252 kΩ", 20: "Termistor 3 kΩ",
    21: "Termistor 5 kΩ", 22: "Termistor 10 kΩ", 23: "Termistor 30 kΩ",
    24: "Termistor YSI-400", 25: "Termistor Spectrum 1 kΩ",
    26: "Termistor Steinhart-Hart", 27: "Termistor por tabla", 28: "Diodo",
    29: "Resistencia de referencia", 30: "ADC directo", 31: "Reservado",
}
RTD_WIRES = {0: "2 hilos", 1: "3 hilos", 2: "4 hilos", 3: "4 hilos, Rsense Kelvin"}
RTD_CURRENT = {0: "Reservada", 1: "5 µA", 2: "10 µA", 3: "25 µA", 4: "50 µA",
               5: "100 µA", 6: "250 µA", 7: "500 µA", 8: "1 mA"}
RTD_CURVE = {0: "Europea (α=0,00385)", 1: "Americana (α=0,003911)",
             2: "Japonesa (α=0,003916)", 3: "ITS-90 (α=0,003926)"}


def decode_reg(reg: str, v: int) -> List[Tuple[str, str]]:
    """Campos legibles de un registro de configuración."""
    if reg == "MASK":
        chans = [f"CH{c}" for c in range(1, NUM_CH + 1) if (v >> (c - 1)) & 1]
        extra = v >> NUM_CH
        return [
            ("Canales activos", ", ".join(chans) if chans else "ninguno"),
            ("Nº de canales", str(len(chans))),
            ("Bits 31:20 (reservados)", f"0x{extra:03X}"),
        ]
    stype = v >> 27
    rows = [("Tipo de sensor (31:27)", f"{stype} · {SENSOR_TYPES.get(stype, '?')}")]
    if 10 <= stype <= 18:
        rs = (v >> 22) & 0x1F
        rows += [
            ("Canal Rsense (26:22)", f"CH{rs}" if rs else "ninguno"),
            ("Hilos (21:20)", RTD_WIRES[(v >> 20) & 0x3]),
            ("Excitación (19:18)", f"código {(v >> 18) & 0x3:02b}"),
            ("Corriente (17:14)", RTD_CURRENT.get((v >> 14) & 0xF, "Reservada")),
            ("Curva (13:12)", RTD_CURVE[(v >> 12) & 0x3]),
            ("RTD personalizado (11:0)", f"0x{v & 0xFFF:03X}"),
        ]
    elif stype == 29:
        rows.append(("Resistencia (26:0)", f"{(v & 0x7FFFFFF) / 1024:.3f} Ω"))
    else:
        rows.append(("Datos (26:0)", f"0x{v & 0x7FFFFFF:07X}"))
    return rows


# =============================================================================
# Parser de tramas
# =============================================================================

class FrameError(ValueError):
    pass


@dataclass
class TempFrame:
    cyc: int
    values: Dict[str, Tuple[float, int]]


@dataclass
class SanFrame:
    cyc: int
    rw: int
    flg: int
    regs: Dict[str, int]


@dataclass
class SeuFrame:
    cyc: int
    counts: Dict[str, int]
    rwfail: int


def _hex32(s: str) -> int:
    if not s.lower().startswith("0x"):
        raise ValueError(f"se esperaba hexadecimal: {s!r}")
    v = int(s, 16)
    if not 0 <= v <= 0xFFFFFFFF:
        raise ValueError(f"fuera de 32 bits: {s}")
    return v


def parse_frame(line: str):
    """Convierte una línea en TempFrame / SanFrame / SeuFrame.
    Devuelve None si la línea está vacía; lanza FrameError si es inválida."""
    s = line.strip()
    if not s:
        return None
    kind, _, rest = s.partition("|")
    if kind not in ("TEMP", "SAN", "SEU"):
        raise FrameError("tipo de trama desconocido")
    f: Dict[str, str] = {}
    for part in rest.split("|"):
        k, sep, v = part.partition(":")
        if not sep or not k:
            raise FrameError(f"campo mal formado: {part!r}")
        if k in f:
            raise FrameError(f"campo repetido: {k}")
        f[k] = v
    try:
        cyc = int(f.pop("CYC"))
        if kind == "TEMP":
            vals = {}
            for k in TEMP_KEYS:
                t, _, fl = f.pop(k).rpartition(":")
                fault = _hex32(fl)
                if fault > 0xFF:
                    raise ValueError(f"byte de fallo fuera de rango en {k}")
                vals[k] = (float(t), fault)
            frame = TempFrame(cyc, vals)
        elif kind == "SAN":
            rw = int(f.pop("RW"))
            if rw not in (-1, 0, 1):
                raise ValueError(f"RW inesperado: {rw}")
            flg = _hex32(f.pop("FLG"))
            regs = {r: _hex32(f.pop(r)) for r in REG_NAMES}
            frame = SanFrame(cyc, rw, flg, regs)
        else:
            counts = {r: int(f.pop(r)) for r in REG_NAMES}
            frame = SeuFrame(cyc, counts, int(f.pop("RWFAIL")))
    except KeyError as e:
        raise FrameError(f"falta el campo {e.args[0]}") from None
    except ValueError as e:
        raise FrameError(f"valor inválido ({e})") from None
    if f:
        raise FrameError("campos inesperados: " + ", ".join(f))
    return frame


# =============================================================================
# Modelo: estado de la prueba y detección de eventos (sin interfaz)
# =============================================================================

SEVERITY_ORDER = {"info": 0, "good": 1, "warning": 2, "serious": 3, "critical": 4}
STALE_WARN_S = 8.0       # un ciclo real dura ~3 s
STALE_CRIT_S = 15.0
COMM_LOSS_MIN_REGS = 15  # tantos registros alterados a la vez = probable falla SPI


@dataclass
class Event:
    ts: float
    cyc: Optional[int]
    severity: str
    kind: str
    reg: str = ""
    read: Optional[int] = None
    gold: Optional[int] = None
    bits: List[int] = field(default_factory=list)
    detail: str = ""
    idx: int = -1


@dataclass
class FeedResult:
    frame: object = None
    error: str = ""
    events: List[Event] = field(default_factory=list)


class Monitor:
    """Consume líneas UART y mantiene el estado de la prueba."""

    HISTORY_MAX = 50000

    def __init__(self):
        self.reset()

    def reset(self):
        self.n_frames = 0
        self.n_errors = 0
        self.ignore_next_error = False
        self.last_cyc: Optional[int] = None
        self.last_ts: Optional[float] = None
        self.period: Optional[float] = None
        self._last_temp_ts: Optional[float] = None
        self.stale_reported = False
        # Temperaturas
        self.temp: Optional[TempFrame] = None
        self.ref_timeouts = 0
        self.dut_timeouts = 0
        self.ref_timeout_now = False
        self.dut_timeout_now = False
        # Sanidad
        self.san: Optional[SanFrame] = None
        self._prev_san: Optional[SanFrame] = None
        self._prev_flagged: set = set()
        self.flagged: set = set()
        self.new_now: set = set()
        self.persistent: set = set()
        self.comm_suspect = False
        self.ev_counts = {r: 0 for r in REG_NAMES}
        self.bit_hist = {r: collections.Counter() for r in REG_NAMES}
        self.events_total = 0
        self.rw_fail_events = 0
        self.comm_loss_events = 0
        self.resets = 0
        self.lost_cycles = 0
        # Contadores del firmware
        self.fw_counts = {r: 0 for r in REG_NAMES}
        self.fw_rwfail = 0
        self.fw_total = 0
        # Historial para gráficos
        self.h_cyc: List[int] = []
        self.h_ts: List[float] = []
        self.h_ref: List[float] = []
        self.h_mean: List[float] = []
        self.h_min: List[float] = []
        self.h_max: List[float] = []
        self.h_ch: Dict[int, List[float]] = {c: [] for c in DUT_CHANNELS}
        self.s_cyc: List[int] = []
        self.s_ev: List[int] = []
        self.s_fw: List[int] = []
        self.events: List[Event] = []

    # ------------------------------------------------------------------
    def _ev(self, out: List[Event], ts, cyc, sev, kind, detail="", **kw):
        e = Event(ts, cyc, sev, kind, detail=detail, idx=len(self.events), **kw)
        out.append(e)
        self.events.append(e)
        return e

    def add_event(self, ts, sev, kind, detail="") -> Event:
        e = Event(ts, self.last_cyc, sev, kind, detail=detail, idx=len(self.events))
        self.events.append(e)
        return e

    def feed(self, line: str, ts: float) -> Optional[FeedResult]:
        try:
            frame = parse_frame(line)
        except FrameError as e:
            if self.ignore_next_error:
                self.ignore_next_error = False
                return FeedResult(error=f"línea parcial descartada ({e})")
            self.n_errors += 1
            return FeedResult(error=str(e))
        if frame is None:
            return None
        self.ignore_next_error = False
        res = FeedResult(frame=frame)
        self.n_frames += 1
        if self.stale_reported:
            self.stale_reported = False
            self._ev(res.events, ts, frame.cyc, "good", "DATOS",
                     "Se reciben datos nuevamente")
        self.last_ts = ts
        self._check_cycle(frame.cyc, ts, res.events)
        if isinstance(frame, TempFrame):
            self._on_temp(frame, ts, res.events)
        elif isinstance(frame, SanFrame):
            self._on_san(frame, ts, res.events)
        else:
            self._on_seu(frame, ts, res.events)
        return res

    def check_stale(self, now: float) -> Optional[Event]:
        if self.last_ts is None or self.stale_reported:
            return None
        age = now - self.last_ts
        if age >= STALE_CRIT_S:
            self.stale_reported = True
            return self.add_event(
                now, "critical", "SIN DATOS",
                f"{age:.0f} s sin tramas: el micro puede estar colgado (el firmware no "
                "tiene watchdog), reiniciándose o el cable está desconectado")
        return None

    # ------------------------------------------------------------------
    def _check_cycle(self, cyc: int, ts: float, out: List[Event]):
        last = self.last_cyc
        if last is not None:
            if cyc < last:
                self.resets += 1
                self._prev_san = None
                self._prev_flagged = set()
                self._ev(out, ts, cyc, "serious", "REINICIO",
                         f"El contador de ciclos volvió de {last} a {cyc}: el micro se "
                         "reinició y los contadores del firmware empiezan de cero")
            elif cyc > last + 1:
                lost = cyc - last - 1
                self.lost_cycles += lost
                self._ev(out, ts, cyc, "warning", "CICLOS PERDIDOS",
                         f"Faltan {lost} ciclo(s) entre {last} y {cyc}")
        self.last_cyc = cyc

    def _on_temp(self, fr: TempFrame, ts: float, out: List[Event]):
        self.temp = fr
        ref_t, ref_f = fr.values["C0_CH4"]
        self.ref_timeout_now = ref_f == FAULT_TIMEOUT and not temp_valid(ref_t)
        self.dut_timeout_now = all(
            fr.values[f"C1_CH{c}"][1] == FAULT_TIMEOUT and not temp_valid(fr.values[f"C1_CH{c}"][0])
            for c in DUT_CHANNELS)
        if self.ref_timeout_now:
            self.ref_timeouts += 1
            self._ev(out, ts, fr.cyc, "warning", "TIMEOUT REF",
                     "El chip #0 (referencia) no terminó la conversión de CH4")
        if self.dut_timeout_now:
            self.dut_timeouts += 1
            self._ev(out, ts, fr.cyc, "warning", "TIMEOUT DUT",
                     "El chip #1 (DUT) no terminó la conversión múltiple: no se "
                     "reescribe su memoria en este ciclo")
        if self._last_temp_ts is not None:
            dtp = ts - self._last_temp_ts
            if 0 < dtp < 60:
                self.period = dtp if self.period is None else 0.8 * self.period + 0.2 * dtp
        self._last_temp_ts = ts
        # Historial
        nan = float("nan")
        dut = []
        for c in DUT_CHANNELS:
            t = fr.values[f"C1_CH{c}"][0]
            t = t if temp_valid(t) else nan
            self.h_ch[c].append(t)
            if not math.isnan(t):
                dut.append(t)
        self.h_cyc.append(fr.cyc)
        self.h_ts.append(ts)
        self.h_ref.append(ref_t if temp_valid(ref_t) else nan)
        self.h_mean.append(sum(dut) / len(dut) if dut else nan)
        self.h_min.append(min(dut) if dut else nan)
        self.h_max.append(max(dut) if dut else nan)
        if len(self.h_cyc) > self.HISTORY_MAX:
            cut = len(self.h_cyc) - self.HISTORY_MAX
            for lst in [self.h_cyc, self.h_ts, self.h_ref, self.h_mean,
                        self.h_min, self.h_max, *self.h_ch.values()]:
                del lst[:cut]

    def _on_san(self, fr: SanFrame, ts: float, out: List[Event]):
        flagged = {r for r in REG_NAMES if fr.regs[r] != golden(r)}
        flg_set = {r for r in REG_NAMES if (fr.flg >> reg_flag_bit(r)) & 1}
        if flagged != flg_set:
            self._ev(out, ts, fr.cyc, "warning", "FLG INCONSISTENTE",
                     "El campo FLG no coincide con los registros enviados "
                     "(posible corrupción en la UART)")
        prev = self._prev_san if (self._prev_san and self._prev_san.cyc == fr.cyc - 1) else None
        new, persistent = set(), set()
        for r in flagged:
            same_as_before = (prev is not None and prev.rw != 1 and r in self._prev_flagged
                              and prev.regs[r] == fr.regs[r])
            (persistent if same_as_before else new).add(r)
        values = list(fr.regs.values())
        self.comm_suspect = (len(flagged) >= COMM_LOSS_MIN_REGS
                             or all(v == 0 for v in values)
                             or all(v == 0xFFFFFFFF for v in values))
        if self.comm_suspect:
            if new:
                self.comm_loss_events += 1
                self._ev(out, ts, fr.cyc, "critical", "SPI?",
                         f"{len(flagged)} de 21 registros distintos de la copia maestra: "
                         "probable pérdida de comunicación con el DUT (no se cuentan como SEU)")
        else:
            for r in sorted(new, key=REG_NAMES.index):
                bits = flipped_bits(fr.regs[r], golden(r))
                self.ev_counts[r] += 1
                self.events_total += 1
                self.bit_hist[r].update(bits)
                self._ev(out, ts, fr.cyc, "serious", "SEU", reg=r, read=fr.regs[r],
                         gold=golden(r), bits=bits,
                         detail=f"{len(bits)} bit(s) invertido(s) en 0x{reg_addr(r):03X}")
        if fr.rw == 0:
            self.rw_fail_events += 1
            self._ev(out, ts, fr.cyc, "critical", "REESCRITURA FALLÓ",
                     "La relectura tras reescribir no coincide con la copia maestra "
                     "(posible daño permanente o problema de SPI)")
        self.flagged, self.new_now, self.persistent = flagged, new, persistent
        self.san = fr
        self._prev_san, self._prev_flagged = fr, flagged

    def _on_seu(self, fr: SeuFrame, ts: float, out: List[Event]):
        self.fw_counts = dict(fr.counts)
        self.fw_rwfail = fr.rwfail
        self.fw_total = sum(fr.counts.values())
        self.s_cyc.append(fr.cyc)
        self.s_ev.append(self.events_total)
        self.s_fw.append(self.fw_total)
        if len(self.s_cyc) > self.HISTORY_MAX:
            cut = len(self.s_cyc) - self.HISTORY_MAX
            for lst in (self.s_cyc, self.s_ev, self.s_fw):
                del lst[:cut]


# =============================================================================
# Fuentes de datos: puerto serie y simulador
# =============================================================================

class SerialSource(threading.Thread):
    def __init__(self, port: str, baud: int, out: queue.Queue):
        super().__init__(daemon=True)
        self.port, self.baud, self.out = port, baud, out
        self._stop_ev = threading.Event()
        self.ser = None

    def open(self):
        kw = {"exclusive": True} if os.name == "posix" else {}
        self.ser = serial.Serial(self.port, self.baud, timeout=0.2, **kw)
        self.ser.reset_input_buffer()

    def run(self):
        buf = b""
        try:
            while not self._stop_ev.is_set():
                chunk = self.ser.read(self.ser.in_waiting or 1)
                if not chunk:
                    continue
                buf += chunk
                while b"\n" in buf:
                    raw, buf = buf.split(b"\n", 1)
                    text = raw.decode("ascii", errors="replace").rstrip("\r")
                    self.out.put(("line", time.time(), text))
                if len(buf) > 4096:  # basura sin salto de línea
                    self.out.put(("line", time.time(), buf.decode("ascii", "replace")))
                    buf = b""
        except Exception as e:  # desconexión del USB, etc.
            if not self._stop_ev.is_set():
                msg = f"Se perdió el puerto {self.port}: {e}"
                if "multiple access" in str(e):
                    msg = (f"Otro programa está leyendo {self.port} (terminal serie, script de "
                           "adquisición…). Ciérrelo: dos lectores se reparten los bytes.")
                self.out.put(("closed", msg))
        finally:
            try:
                self.ser.close()
            except Exception:
                pass

    def stop(self):
        self._stop_ev.set()


class Simulator:
    """Imita el firmware: conversiones, SEU aleatorios, timeouts y reescrituras."""

    def __init__(self, seed=None, p_seu=0.08):
        self.rng = random.Random(seed)
        self.p_seu = p_seu
        self.offsets = {c: self.rng.uniform(-0.15, 0.15) for c in DUT_CHANNELS}
        self._boot()

    def _boot(self):
        self.cyc = 0
        self.mem = {r: golden(r) for r in REG_NAMES}
        self.counts = {r: 0 for r in REG_NAMES}
        self.rwfail = 0

    def step(self) -> List[str]:
        rng = self.rng
        if self.cyc > 30 and rng.random() < 0.002:
            self._boot()
        self.cyc += 1
        # Radiación sobre la memoria del DUT
        if rng.random() < self.p_seu:
            for _ in range(2 if rng.random() < 0.15 else 1):
                r = rng.choice(REG_NAMES)
                self.mem[r] ^= 1 << rng.randrange(32)
        ref_to = rng.random() < 0.01
        dut_to = rng.random() < 0.03
        base = 23.0 + 1.5 * math.sin(2 * math.pi * self.cyc / 400)

        def fmt(t, fault):
            return f"{t:.2f}:0x{fault:02X}"

        parts = [f"TEMP|CYC:{self.cyc}"]
        parts.append("C0_CH4:" + (fmt(TEMP_INVALID, 0xFF) if ref_to
                                  else fmt(base + rng.gauss(0, 0.02), 0x01)))
        for c in DUT_CHANNELS:
            if dut_to:
                v = fmt(TEMP_INVALID, 0xFF)
            elif rng.random() < 0.004:
                v = fmt(TEMP_INVALID, 0x09)          # sobre rango -> descartado
            else:
                v = fmt(base + 0.6 + self.offsets[c] + rng.gauss(0, 0.03), 0x01)
            parts.append(f"C1_CH{c}:{v}")
        temp = "|".join(parts)

        # Scrubbing (volcado -> comparación -> reescritura -> verificación)
        read = dict(self.mem)
        flags = 0
        for r in REG_NAMES:
            if read[r] != golden(r):
                self.counts[r] += 1
                flags |= 1 << reg_flag_bit(r)
        if dut_to:
            rw = -1
        else:
            self.mem = {r: golden(r) for r in REG_NAMES}
            if rng.random() < 0.01:
                r = rng.choice(REG_NAMES)
                self.mem[r] ^= 1 << rng.randrange(32)
                rw = 0
                self.rwfail += 1
            else:
                rw = 1
        san = (f"SAN|CYC:{self.cyc}|RW:{rw}|FLG:0x{flags:06X}|"
               + "|".join(f"{r}:0x{read[r]:08X}" for r in REG_NAMES))
        seu = (f"SEU|CYC:{self.cyc}|"
               + "|".join(f"{r}:{self.counts[r]}" for r in REG_NAMES)
               + f"|RWFAIL:{self.rwfail}")
        lines = [temp, san, seu]
        if rng.random() < 0.006:  # ruido en la UART
            i = rng.randrange(3)
            cut = rng.randrange(5, len(lines[i]))
            lines[i] = lines[i][:cut] + "#" + lines[i][cut + 3:]
        return lines


class SimSource(threading.Thread):
    def __init__(self, out: queue.Queue, period: float = 1.0):
        super().__init__(daemon=True)
        self.out, self.period = out, period
        self.sim = Simulator()
        self._stop_ev = threading.Event()

    def run(self):
        while not self._stop_ev.is_set():
            for line in self.sim.step():
                self.out.put(("line", time.time(), line))
                self._stop_ev.wait(0.02)
            self._stop_ev.wait(self.period)

    def stop(self):
        self._stop_ev.set()


# =============================================================================
# Grabación en disco
# =============================================================================

class Recorder:
    def __init__(self):
        self.base: Optional[str] = None
        self._raw = self._temp = self._ev = None
        self._tw = self._ew = None

    @property
    def active(self) -> bool:
        return self.base is not None

    def start(self, base: str):
        self.stop()
        os.makedirs(os.path.dirname(base) or ".", exist_ok=True)
        self.base = base
        self._raw = open(base + "_raw.log", "a", encoding="utf-8", buffering=1)
        self._temp = open(base + "_temperaturas.csv", "a", newline="", encoding="utf-8")
        self._ev = open(base + "_eventos.csv", "a", newline="", encoding="utf-8")
        self._tw = csv.writer(self._temp)
        self._ew = csv.writer(self._ev)
        if self._temp.tell() == 0:
            self._tw.writerow(["hora_pc", "ciclo"] + [x for k in TEMP_KEYS for x in (k, k + "_fallo")])
        if self._ev.tell() == 0:
            self._ew.writerow(["hora_pc", "ciclo", "severidad", "tipo", "registro",
                               "leido", "maestro", "bits", "detalle"])

    def stop(self):
        for f in (self._raw, self._temp, self._ev):
            if f:
                f.close()
        self.base = None
        self._raw = self._temp = self._ev = None

    def raw(self, ts: float, line: str):
        if self._raw:
            self._raw.write(f"{iso(ts)}\t{line}\n")

    def temp(self, ts: float, fr: TempFrame):
        if self._tw:
            row = [iso(ts), fr.cyc]
            for k in TEMP_KEYS:
                t, f = fr.values[k]
                row += [f"{t:.2f}", f"0x{f:02X}"]
            self._tw.writerow(row)
            self._temp.flush()

    def event(self, e: Event):
        if self._ew:
            self._ew.writerow(event_row(e))
            self._ev.flush()


def iso(ts: float) -> str:
    return dt.datetime.fromtimestamp(ts).isoformat(timespec="milliseconds")


def event_row(e: Event) -> list:
    return [iso(e.ts), "" if e.cyc is None else e.cyc, e.severity, e.kind, e.reg,
            "" if e.read is None else f"0x{e.read:08X}",
            "" if e.gold is None else f"0x{e.gold:08X}",
            " ".join(str(b) for b in e.bits), e.detail]


RAW_TS_RE = re.compile(r"^(\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d(?:\.\d+)?)\t(.*)$")


def read_log_lines(path: str) -> List[Tuple[float, str]]:
    """Lee un registro *_raw.log (hora<TAB>línea) o una captura simple de terminal."""
    out = []
    now = time.time()
    with open(path, encoding="utf-8", errors="replace") as fh:
        for i, line in enumerate(fh):
            line = line.rstrip("\r\n")
            m = RAW_TS_RE.match(line)
            if m:
                try:
                    ts = dt.datetime.fromisoformat(m.group(1)).timestamp()
                except ValueError:
                    ts = now + i * 1e-3
                out.append((ts, m.group(2)))
            else:
                out.append((now + i * 1e-3, line))
    return out


# =============================================================================
# Interfaz gráfica
# =============================================================================

# Paleta oscura (superficies, tintas y colores de estado reservados)
PAGE = "#0b0b0b"
SURFACE = "#191919"
SURFACE2 = "#232323"
BORDER = "#303030"
AXIS = "#474747"
TEXT = "#efefef"
MUTED = "#9c9c9c"
ACCENT = "#338ced"
SERIES = ["#338ced", "#e76624", "#00a888"]    # categóricos 1-3 (validados en oscuro)
STATUS = {"good": "#0aac23", "warning": "#fbb315", "serious": "#f18a59",
          "critical": "#dc3c3d", "info": ACCENT, "neutral": MUTED}
ICON = {"good": "✔", "warning": "▲", "serious": "◆", "critical": "✖",
        "info": "●", "neutral": "●"}
SEV_LABEL = {"good": "OK", "warning": "Aviso", "serious": "Atención",
             "critical": "Crítico", "info": "Info"}
ROW_TINT = {"critical": "#2b1616", "serious": "#2a1d14", "warning": "#29230f"}


def _pick_font(tkfont, root, candidates, fallback):
    fams = set(tkfont.families(root))
    for c in candidates:
        if c in fams:
            return c
    return fallback


class Tooltip:
    def __init__(self, widget, text_fn, fonts):
        self.widget, self.text_fn, self.fonts = widget, text_fn, fonts
        self.tip = None
        widget.bind("<Enter>", self._show, add="+")
        widget.bind("<Leave>", self._hide, add="+")

    def _show(self, _e=None):
        import tkinter as tk
        text = self.text_fn()
        if not text:
            return
        self._hide()
        x = self.widget.winfo_rootx() + 12
        y = self.widget.winfo_rooty() + self.widget.winfo_height() + 4
        self.tip = tw = tk.Toplevel(self.widget)
        tw.wm_overrideredirect(True)
        tw.wm_geometry(f"+{x}+{y}")
        tk.Label(tw, text=text, justify="left", bg=SURFACE2, fg=TEXT, padx=10, pady=6,
                 font=self.fonts["small"], highlightthickness=1,
                 highlightbackground=BORDER).pack()

    def _hide(self, _e=None):
        if self.tip:
            self.tip.destroy()
            self.tip = None


def run_gui(args):
    import tkinter as tk
    from tkinter import ttk, filedialog, messagebox
    from tkinter import font as tkfont

    try:
        import matplotlib
        matplotlib.use("TkAgg")
        from matplotlib.figure import Figure
        from matplotlib.ticker import MaxNLocator
        globals()["MaxNLocator"] = MaxNLocator
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
        have_mpl = True
    except Exception:
        have_mpl = False

    root = tk.Tk()
    root.title("LTC2984 · Monitor de radiación")
    root.configure(bg=PAGE)
    sw, sh = root.winfo_screenwidth(), root.winfo_screenheight()
    root.geometry(f"{min(1480, sw - 40)}x{min(960, sh - 80)}")
    root.minsize(min(1240, sw - 40), min(780, sh - 80))

    ui = _pick_font(tkfont, root, ["Inter", "Cantarell", "Ubuntu", "Segoe UI",
                                   "Noto Sans", "DejaVu Sans"], "TkDefaultFont")
    mono = _pick_font(tkfont, root, ["JetBrains Mono", "Ubuntu Mono", "DejaVu Sans Mono",
                                     "Consolas", "Menlo"], "TkFixedFont")
    F = {
        "title": (ui, 15, "bold"), "h2": (ui, 11, "bold"), "body": (ui, 10),
        "small": (ui, 9), "smallb": (ui, 8, "bold"), "kpi": (ui, 15, "bold"),
        "temp": (ui, 19, "bold"), "mono": (mono, 10), "monos": (mono, 9),
        "monob": (mono, 10, "bold"), "big": (ui, 14, "bold"),
    }

    # ---- Estilos ttk ----
    st = ttk.Style(root)
    st.theme_use("clam")
    st.configure(".", background=PAGE, foreground=TEXT, font=F["body"],
                 bordercolor=BORDER, lightcolor=SURFACE, darkcolor=SURFACE,
                 troughcolor=SURFACE, focuscolor=ACCENT)
    st.configure("TFrame", background=PAGE)
    st.configure("Surface.TFrame", background=SURFACE)
    st.configure("TNotebook", background=PAGE, borderwidth=0, tabmargins=(12, 6, 12, 0))
    st.configure("TNotebook.Tab", background=PAGE, foreground=MUTED, padding=(16, 7),
                 borderwidth=0, font=F["h2"])
    st.configure("TNotebook.Tab", bordercolor=PAGE, lightcolor=PAGE, darkcolor=PAGE)
    st.map("TNotebook.Tab", background=[("selected", SURFACE)],
           lightcolor=[("selected", SURFACE)], bordercolor=[("selected", BORDER)],
           foreground=[("selected", TEXT), ("active", TEXT)])
    st.configure("TButton", background=SURFACE2, foreground=TEXT, padding=(10, 5),
                 borderwidth=1, relief="flat")
    st.map("TButton", background=[("disabled", SURFACE), ("active", "#2e2e2e")],
           foreground=[("disabled", "#5c5c5c")])
    st.configure("Accent.TButton", background=ACCENT, foreground="#ffffff",
                 font=(ui, 10, "bold"))
    st.map("Accent.TButton", background=[("disabled", SURFACE), ("active", "#4a9bf0")])
    st.configure("Rec.TButton", background=SURFACE2, foreground=TEXT)
    st.configure("RecOn.TButton", background=STATUS["critical"], foreground="#ffffff",
                 font=(ui, 10, "bold"))
    st.map("RecOn.TButton", background=[("active", "#e85556")])
    st.configure("TCombobox", fieldbackground=SURFACE2, background=SURFACE2,
                 foreground=TEXT, arrowcolor=TEXT, padding=4, selectbackground=SURFACE2,
                 selectforeground=TEXT)
    st.map("TCombobox", fieldbackground=[("readonly", SURFACE2)],
           foreground=[("readonly", TEXT)])
    root.option_add("*TCombobox*Listbox.background", SURFACE2)
    root.option_add("*TCombobox*Listbox.foreground", TEXT)
    root.option_add("*TCombobox*Listbox.selectBackground", ACCENT)
    root.option_add("*TCombobox*Listbox.font", F["body"])
    st.configure("TCheckbutton", background=SURFACE, foreground=MUTED, font=F["small"],
                 indicatorbackground=SURFACE2, indicatorforeground=TEXT)
    st.map("TCheckbutton", background=[("active", SURFACE)],
           indicatorbackground=[("selected", ACCENT)])
    st.configure("Treeview", background=SURFACE, fieldbackground=SURFACE, foreground=TEXT,
                 rowheight=24, borderwidth=0, font=F["body"])
    st.map("Treeview", background=[("selected", "#1f3b5c")])
    st.configure("Treeview.Heading", background=SURFACE2, foreground=MUTED,
                 font=F["smallb"], relief="flat", padding=(6, 5))
    st.map("Treeview.Heading", background=[("active", SURFACE2)])
    for orient in ("Vertical", "Horizontal"):
        st.configure(f"{orient}.TScrollbar", background=SURFACE2, troughcolor=SURFACE,
                     arrowcolor=MUTED, borderwidth=0)

    App(root, args, F, tk, ttk, filedialog, messagebox,
        Figure if have_mpl else None, FigureCanvasTkAgg if have_mpl else None)
    root.mainloop()


class App:
    CHART_WINDOWS = {"Últimos 100 ciclos": 100, "Últimos 500 ciclos": 500,
                     "Últimos 2000 ciclos": 2000, "Todo": 0}

    def __init__(self, root, args, F, tk, ttk, filedialog, messagebox, Figure, FigureCanvas):
        self.root, self.args, self.F = root, args, F
        self.tk, self.ttk = tk, ttk
        self.filedialog, self.messagebox = filedialog, messagebox
        self.Figure, self.FigureCanvas = Figure, FigureCanvas
        self.q: queue.Queue = queue.Queue()
        self.mon = Monitor()
        self.rec = Recorder()
        self.source = None
        self.mode = "idle"            # idle | serial | sim | replay
        self.replay: collections.deque = collections.deque()
        self.selected_reg = "CH4"
        self.follow_seu = tk.BooleanVar(value=True)
        self.autoscroll = tk.BooleanVar(value=True)
        self.chart_dirty = True
        self.console_lines = 0
        self.tree_rows = 0
        self.dirty: set = set()

        self._build_header()
        self._build_kpis()
        self._build_tabs()
        self._build_statusbar()
        self._refresh_ports()
        self._render_regs()
        self._render_detail()
        self._set_mode("idle")

        root.protocol("WM_DELETE_WINDOW", self._on_close)
        root.after(80, self._poll)
        root.after(1000, self._tick)

        if args.record:
            self._start_recording(os.path.join(os.path.expanduser(args.record),
                                               "ltc2984_" + time.strftime("%Y%m%d_%H%M%S")))
        if args.sim:
            root.after(200, self._start_sim)
        elif args.replay:
            root.after(200, lambda: self._load_replay(args.replay))
        elif args.port:
            self.port_var.set(args.port)
            root.after(200, self._connect)

    # ------------------------------------------------------------------ UI
    def _label(self, master, text="", font="body", fg=TEXT, bg=SURFACE, **kw):
        return self.tk.Label(master, text=text, font=self.F[font], fg=fg, bg=bg, **kw)

    def _section(self, master, title, subtitle=""):
        tk = self.tk
        box = tk.Frame(master, bg=SURFACE, highlightthickness=1, highlightbackground=BORDER)
        hdr = tk.Frame(box, bg=SURFACE)
        hdr.pack(fill="x", padx=14, pady=(10, 6))
        self._label(hdr, title, "h2").pack(side="left")
        if subtitle:
            self._label(hdr, "  " + subtitle, "small", MUTED).pack(side="left")
        body = tk.Frame(box, bg=SURFACE)
        body.pack(fill="both", expand=True, padx=14, pady=(0, 12))
        box.header = hdr
        return box, body

    def _build_header(self):
        tk, ttk = self.tk, self.ttk
        bar = tk.Frame(self.root, bg=SURFACE, highlightthickness=1, highlightbackground=BORDER)
        bar.pack(fill="x", padx=12, pady=(12, 8))
        left = tk.Frame(bar, bg=SURFACE)
        left.pack(side="left", padx=14, pady=10)
        self._label(left, "LTC2984 · Monitor", "title").pack(anchor="w")
        pill = tk.Frame(left, bg=SURFACE)
        pill.pack(anchor="w", pady=(2, 0))
        self.pill_icon = self._label(pill, "●", "body", MUTED)
        self.pill_icon.pack(side="left")
        self.pill_text = self._label(pill, "Desconectado", "body")
        self.pill_text.pack(side="left", padx=(5, 0))

        ctr = tk.Frame(bar, bg=SURFACE)
        ctr.pack(side="left", padx=8)
        self._label(ctr, "Puerto", "smallb", MUTED).grid(row=0, column=0, sticky="w")
        self._label(ctr, "Baudios", "smallb", MUTED).grid(row=0, column=2, sticky="w")
        self.port_var = tk.StringVar()
        self.port_cb = ttk.Combobox(ctr, textvariable=self.port_var, width=24)
        self.port_cb.grid(row=1, column=0, padx=(0, 4))
        ttk.Button(ctr, text="⟳", width=3, command=self._refresh_ports).grid(row=1, column=1, padx=(0, 10))
        self.baud_var = tk.StringVar(value=str(self.args.baud))
        ttk.Combobox(ctr, textvariable=self.baud_var, width=8,
                     values=["9600", "57600", "115200", "230400", "460800"]).grid(row=1, column=2, padx=(0, 10))
        self.btn_conn = ttk.Button(ctr, text="Conectar", style="Accent.TButton", command=self._toggle_connect)
        self.btn_conn.grid(row=1, column=3, padx=3)
        self.btn_sim = ttk.Button(ctr, text="Simular", width=17, command=self._toggle_sim)
        self.btn_sim.grid(row=1, column=4, padx=3)
        self.btn_open = ttk.Button(ctr, text="Abrir…", command=self._ask_replay)
        self.btn_open.grid(row=1, column=5, padx=3)
        self.btn_rec = ttk.Button(ctr, text="●  Grabar", style="Rec.TButton", command=self._toggle_record)
        self.btn_rec.grid(row=1, column=6, padx=3)
        ttk.Button(ctr, text="Limpiar", command=self._clear).grid(row=1, column=7, padx=3)


    def _kpi(self, master, title):
        tk = self.tk
        f = tk.Frame(master, bg=SURFACE, highlightthickness=1, highlightbackground=BORDER,
                     padx=12, pady=8)
        self._label(f, title.upper(), "smallb", MUTED).pack(anchor="w")
        row = tk.Frame(f, bg=SURFACE)
        row.pack(anchor="w", fill="x")
        f.icon = self._label(row, "", "kpi", MUTED)
        f.icon.pack(side="left")
        f.value = self._label(row, "—", "kpi", anchor="w")
        f.value.pack(side="left")
        f.sub = self._label(f, " ", "small", MUTED, anchor="w", justify="left", width=1)
        f.sub.pack(anchor="w", fill="x")
        return f

    def _set_kpi(self, k, value, sub=None, level=None):
        k.value.config(text=value)
        if sub is not None:
            k.sub.config(text=sub)
        if level:
            k.icon.config(text=ICON[level] + " ", fg=STATUS[level])
        else:
            k.icon.config(text="")

    def _build_kpis(self):
        tk = self.tk
        row = tk.Frame(self.root, bg=PAGE)
        row.pack(fill="x", padx=12, pady=(0, 8))
        names = [("cyc", "Ciclo"), ("age", "Último dato"), ("ref", "Chip #0 · REF"),
                 ("dut", "Chip #1 · DUT"), ("rw", "Reescritura"), ("seu", "SEU detectados"),
                 ("rwfail", "Fallos reescritura"), ("err", "Tramas UART")]
        self.k = {}
        for i, (key, title) in enumerate(names):
            self.k[key] = self._kpi(row, title)
            self.k[key].grid(row=0, column=i, sticky="nsew", padx=(0 if i == 0 else 6, 0))
            row.columnconfigure(i, weight=1, uniform="kpi")

    def _build_tabs(self):
        ttk = self.ttk
        self.nb = ttk.Notebook(self.root)
        self.nb.pack(fill="both", expand=True, padx=12)
        self.tab_panel = ttk.Frame(self.nb, style="TFrame")
        self.tab_chart = ttk.Frame(self.nb, style="TFrame")
        self.tab_events = ttk.Frame(self.nb, style="TFrame")
        self.tab_console = ttk.Frame(self.nb, style="TFrame")
        self.nb.add(self.tab_panel, text="Panel")
        self.nb.add(self.tab_chart, text="Gráficos")
        self.nb.add(self.tab_events, text="Eventos")
        self.nb.add(self.tab_console, text="Consola")
        self.nb.bind("<<NotebookTabChanged>>", lambda e: self._on_tab())
        self._build_panel()
        self._build_charts()
        self._build_events()
        self._build_console()

    # ---- Panel: temperaturas + mapa de registros + detalle ----
    def _build_panel(self):
        tk = self.tk
        p = self.tab_panel
        p.columnconfigure(0, weight=3)
        p.columnconfigure(1, weight=2, minsize=470)
        p.rowconfigure(1, weight=1)

        box, body = self._section(p, "Temperaturas", "°C · REF = chip #0 fuera del haz, PT1000 irradiada · DUT = chip #1 en el haz · pase el cursor para ver el byte de fallo")
        box.grid(row=0, column=0, columnspan=2, sticky="nsew", pady=(10, 8))
        self.tiles = {}
        for i, key in enumerate(TEMP_KEYS):
            ch = key.split("_CH")[1]
            title = f"REF · CH{ch}" if key.startswith("C0") else f"DUT · CH{ch}"
            sub = "fuera del haz" if key.startswith("C0") else ""
            t = self._make_tile(body, key, title, sub)
            t.grid(row=i // 5, column=i % 5, sticky="nsew", padx=(0 if i % 5 == 0 else 8, 0),
                   pady=(0 if i < 5 else 8, 0))
        for c in range(5):
            body.columnconfigure(c, weight=1, uniform="tile")

        box, body = self._section(p, "Memoria de configuración del DUT",
                                  "volcado antes de reescribir · clic para ver el detalle")
        box.grid(row=1, column=0, sticky="nsew", padx=(0, 8), pady=(0, 10))
        self.ttk.Checkbutton(box.header, text="Seguir el último SEU",
                             variable=self.follow_seu).pack(side="right")
        self.cells = {}
        for i, r in enumerate(REG_NAMES):
            c = self._make_cell(body, r)
            c.grid(row=i // 7, column=i % 7, sticky="nsew", padx=(0 if i % 7 == 0 else 6, 0),
                   pady=(0 if i < 7 else 6, 0))
        for c in range(7):
            body.columnconfigure(c, weight=1, uniform="cell")
        for r in range(3):
            body.rowconfigure(r, weight=1)

        box, body = self._section(p, "Detalle del registro")
        box.grid(row=1, column=1, sticky="nsew", pady=(0, 10))
        self.detail = self._scrollable(body)

    def _scrollable(self, master):
        """Marco con barra de desplazamiento vertical que aparece solo si hace falta."""
        tk, ttk = self.tk, self.ttk
        cv = tk.Canvas(master, bg=SURFACE, highlightthickness=0, width=300, height=100)
        sb = ttk.Scrollbar(master, orient="vertical", command=cv.yview)
        inner = tk.Frame(cv, bg=SURFACE)
        win = cv.create_window(0, 0, window=inner, anchor="nw")
        cv.configure(yscrollcommand=sb.set)
        cv.pack(side="left", fill="both", expand=True)

        def sync(_e=None):
            cv.itemconfigure(win, width=cv.winfo_width())
            cv.configure(scrollregion=(0, 0, cv.winfo_width(), inner.winfo_reqheight()))
            if inner.winfo_reqheight() > cv.winfo_height() + 2:
                if not sb.winfo_ismapped():
                    sb.pack(side="right", fill="y")
            elif sb.winfo_ismapped():
                sb.pack_forget()
                cv.yview_moveto(0)
        inner.bind("<Configure>", sync)
        cv.bind("<Configure>", sync)

        def wheel(e):
            if not sb.winfo_ismapped():
                return
            step = -1 if (getattr(e, "num", 0) == 4 or getattr(e, "delta", 0) > 0) else 1
            cv.yview_scroll(step * 2, "units")
        for seq in ("<MouseWheel>", "<Button-4>", "<Button-5>"):
            cv.bind_all(seq, lambda e: wheel(e) if str(e.widget).startswith(str(cv)) else None, add="+")
        return inner

    def _make_tile(self, master, key, title, sub):
        tk = self.tk
        f = tk.Frame(master, bg=SURFACE2, padx=12, pady=6)
        f.strip = tk.Frame(f, bg=BORDER, height=3)
        f.strip.pack(fill="x", pady=(0, 4))
        hdr = tk.Frame(f, bg=SURFACE2)
        hdr.pack(fill="x")
        self._label(hdr, title, "h2", bg=SURFACE2).pack(side="left")
        self._label(hdr, "  " + sub, "small", MUTED, bg=SURFACE2).pack(side="left")
        f.fault = self._label(hdr, "", "monos", MUTED, bg=SURFACE2)
        f.fault.pack(side="right")
        mid = tk.Frame(f, bg=SURFACE2)
        mid.pack(fill="x")
        f.val = self._label(mid, "—", "temp", MUTED, bg=SURFACE2, anchor="w", width=8)
        f.val.pack(side="left")
        f.spark = tk.Canvas(mid, width=40, height=34, bg=SURFACE2, highlightthickness=0)
        f.spark.pack(side="left", fill="x", expand=True, padx=(6, 0))
        st = tk.Frame(f, bg=SURFACE2)
        st.pack(fill="x")
        f.icon = self._label(st, "●", "small", MUTED, bg=SURFACE2)
        f.icon.pack(side="left")
        f.state = self._label(st, "Sin datos", "small", bg=SURFACE2)
        f.state.pack(side="left", padx=(4, 0))
        f.delta = self._label(st, " ", "small", MUTED, bg=SURFACE2)
        f.delta.pack(side="right")
        f.hist = collections.deque(maxlen=120)
        f.tip = ""
        f.spark.bind("<Configure>", lambda e, t=f: self._draw_spark(t))
        for w in (f.val, f.icon, f.state, f.fault):
            Tooltip(w, lambda t=f: t.tip, self.F)
        self.tiles[key] = f
        return f

    def _make_cell(self, master, reg):
        tk = self.tk
        f = tk.Frame(master, bg=SURFACE2, padx=8, pady=6, highlightthickness=2,
                     highlightbackground=SURFACE2, cursor="hand2")
        f.strip = tk.Frame(f, bg=BORDER, height=3)
        f.strip.pack(fill="x", pady=(0, 4))
        hdr = tk.Frame(f, bg=SURFACE2)
        hdr.pack(fill="x")
        self._label(hdr, reg, "h2", bg=SURFACE2).pack(side="left")
        self._label(hdr, f"0x{reg_addr(reg):03X}", "monos", MUTED, bg=SURFACE2).pack(side="right")
        f.val = self._label(f, "—", "mono", bg=SURFACE2, anchor="w")
        f.val.pack(fill="x", pady=(2, 0))
        st = tk.Frame(f, bg=SURFACE2)
        st.pack(fill="x")
        f.icon = self._label(st, "●", "small", MUTED, bg=SURFACE2)
        f.icon.pack(side="left")
        f.state = self._label(st, "Sin datos", "small", bg=SURFACE2)
        f.state.pack(side="left", padx=(3, 0))
        f.cnt = self._label(st, "", "small", MUTED, bg=SURFACE2)
        f.cnt.pack(side="right")
        f.tip = ""
        for w in (f.val, f.cnt, f.state):
            Tooltip(w, lambda c=f: c.tip, self.F)

        def bind_all(w):
            w.bind("<Button-1>", lambda e, r=reg: self._select_reg(r))
            for ch in w.winfo_children():
                bind_all(ch)
        bind_all(f)
        self.cells[reg] = f
        return f

    # ---- Gráficos ----
    def _build_charts(self):
        tk, ttk = self.tk, self.ttk
        p = self.tab_chart
        bar = tk.Frame(p, bg=PAGE)
        bar.pack(fill="x", pady=(10, 6))
        self._label(bar, "Ventana", "smallb", MUTED, bg=PAGE).pack(side="left")
        self.win_var = tk.StringVar(value="Últimos 500 ciclos")
        cb = ttk.Combobox(bar, textvariable=self.win_var, state="readonly", width=18,
                          values=list(self.CHART_WINDOWS))
        cb.pack(side="left", padx=(6, 18))
        cb.bind("<<ComboboxSelected>>", lambda e: self._mark_chart())
        self._label(bar, "Canal del DUT destacado", "smallb", MUTED, bg=PAGE).pack(side="left")
        self.hl_var = tk.StringVar(value="Ninguno")
        cb2 = ttk.Combobox(bar, textvariable=self.hl_var, state="readonly", width=10,
                           values=["Ninguno"] + [f"CH{c}" for c in DUT_CHANNELS])
        cb2.pack(side="left", padx=6)
        cb2.bind("<<ComboboxSelected>>", lambda e: self._mark_chart())
        self._label(bar, "Cursor sobre el gráfico: valores del ciclo",
                    "small", MUTED, bg=PAGE).pack(side="right")
        holder = tk.Frame(p, bg=SURFACE, highlightthickness=1, highlightbackground=BORDER)
        holder.pack_propagate(False)
        holder.pack(fill="both", expand=True, pady=(0, 10))
        if self.Figure is None:
            self._label(holder, "matplotlib no está instalado: pip install matplotlib",
                        "h2", MUTED).pack(expand=True)
            self.fig = None
            return
        self.fig = self.Figure(figsize=(10, 6), dpi=100, facecolor=SURFACE)
        self.ax_t = self.fig.add_subplot(2, 1, 1)
        self.ax_s = self.fig.add_subplot(2, 1, 2, sharex=self.ax_t)
        self.fig.subplots_adjust(left=0.06, right=0.985, top=0.92, bottom=0.08, hspace=0.38)
        self.canvas = self.FigureCanvas(self.fig, master=holder)
        self.canvas.get_tk_widget().configure(bg=SURFACE, highlightthickness=0)
        self.canvas.get_tk_widget().pack(fill="both", expand=True, padx=6, pady=6)
        self.canvas.mpl_connect("motion_notify_event", self._on_hover)
        self.canvas.mpl_connect("figure_leave_event", lambda e: self._hide_hover())
        self._view = None
        self._redraw_chart()

    # ---- Eventos ----
    def _build_events(self):
        tk, ttk = self.tk, self.ttk
        p = self.tab_events
        bar = tk.Frame(p, bg=PAGE)
        bar.pack(fill="x", pady=(10, 6))
        self.ev_summary = self._label(bar, "Sin eventos", "body", MUTED, bg=PAGE)
        self.ev_summary.pack(side="left")
        ttk.Button(bar, text="Exportar CSV…", command=self._export_events).pack(side="right")
        self.ev_filter = tk.StringVar(value="Todos")
        cb = ttk.Combobox(bar, textvariable=self.ev_filter, state="readonly", width=22,
                          values=["Todos", "Solo SEU", "Aviso o más grave", "Crítico"])
        cb.pack(side="right", padx=8)
        cb.bind("<<ComboboxSelected>>", lambda e: self._rebuild_tree())
        self._label(bar, "Mostrar", "smallb", MUTED, bg=PAGE).pack(side="right")

        frame = tk.Frame(p, bg=SURFACE, highlightthickness=1, highlightbackground=BORDER)
        frame.pack(fill="both", expand=True, pady=(0, 10))
        cols = ("hora", "ciclo", "sev", "tipo", "reg", "leido", "maestro", "bits", "detalle")
        heads = ("Hora", "Ciclo", "Severidad", "Tipo", "Registro", "Leído", "Maestro",
                 "Bits invertidos", "Detalle")
        widths = (80, 60, 100, 150, 70, 100, 100, 110, 380)
        self.tree = ttk.Treeview(frame, columns=cols, show="headings", selectmode="browse")
        for c, h, w in zip(cols, heads, widths):
            self.tree.heading(c, text=h, anchor="w")
            self.tree.column(c, width=w, minwidth=50, anchor="w", stretch=(c == "detalle"))
        sb = ttk.Scrollbar(frame, orient="vertical", command=self.tree.yview)
        self.tree.configure(yscrollcommand=sb.set)
        self.tree.pack(side="left", fill="both", expand=True)
        sb.pack(side="right", fill="y")
        for sev, tint in ROW_TINT.items():
            self.tree.tag_configure(sev, background=tint)
        self.tree.bind("<Double-1>", self._on_tree_double)

    # ---- Consola ----
    def _build_console(self):
        tk, ttk = self.tk, self.ttk
        p = self.tab_console
        bar = tk.Frame(p, bg=PAGE)
        bar.pack(fill="x", pady=(10, 6))
        self._label(bar, "Líneas recibidas tal cual llegan por la UART", "body", MUTED, bg=PAGE).pack(side="left")
        st = ttk.Style()
        st.configure("Page.TCheckbutton", background=PAGE)
        st.map("Page.TCheckbutton", background=[("active", PAGE)])
        ttk.Checkbutton(bar, text="Desplazamiento automático", variable=self.autoscroll,
                        style="Page.TCheckbutton").pack(side="right")
        frame = tk.Frame(p, bg=SURFACE, highlightthickness=1, highlightbackground=BORDER)
        frame.pack(fill="both", expand=True, pady=(0, 10))
        self.console = tk.Text(frame, bg=SURFACE, fg=TEXT, insertbackground=TEXT,
                               font=self.F["monos"], wrap="none", relief="flat",
                               padx=10, pady=8, highlightthickness=0)
        sb = ttk.Scrollbar(frame, orient="vertical", command=self.console.yview)
        sbx = ttk.Scrollbar(frame, orient="horizontal", command=self.console.xview)
        self.console.configure(yscrollcommand=sb.set, xscrollcommand=sbx.set, state="disabled")
        sbx.pack(side="bottom", fill="x")
        sb.pack(side="right", fill="y")
        self.console.pack(side="left", fill="both", expand=True)
        self.console.tag_configure("ts", foreground=MUTED)
        self.console.tag_configure("kind", foreground=ACCENT, font=self.F["monob"])
        self.console.tag_configure("err", foreground=STATUS["critical"])
        self.console.tag_configure("note", foreground=MUTED)

    def _build_statusbar(self):
        tk = self.tk
        bar = tk.Frame(self.root, bg=PAGE)
        bar.pack(fill="x", padx=14, pady=(0, 8))
        self.status = self._label(bar, "Listo", "small", MUTED, bg=PAGE, anchor="w")
        self.status.pack(side="left")
        self.rec_label = self._label(bar, "", "small", MUTED, bg=PAGE)
        self.rec_label.pack(side="right")

    # ------------------------------------------------------------------ fuentes
    def _refresh_ports(self):
        if list_ports is None:
            self.port_cb.configure(values=[])
            self._status("pyserial no está instalado: pip install pyserial (simulación y reproducción siguen disponibles)")
            return
        ports = sorted(list_ports.comports(), key=lambda p: p.device)
        items = [f"{p.device} — {p.description}" for p in ports]
        self.port_cb.configure(values=items)
        cur = self.port_var.get()
        if not cur or cur not in items:
            pick = next((i for i, p in zip(items, ports)
                         if "stlink" in (p.description + str(p.manufacturer)).lower().replace("-", "")
                         or "stm32" in p.description.lower()), items[0] if items else "")
            self.port_var.set(pick)
        self._status(f"{len(items)} puerto(s) serie encontrados" if items else
                     "No se encontraron puertos serie: conecte la NUCLEO por USB")

    def _toggle_connect(self):
        if self.mode == "serial":
            self._stop_source("Desconectado por el usuario")
        else:
            self._connect()

    def _connect(self):
        if serial is None:
            self.messagebox.showerror("pyserial", "Instale pyserial:\n\n    pip install pyserial")
            return
        port = self.port_var.get().split(" — ")[0].strip()
        if not port:
            self.messagebox.showwarning("Puerto", "Elija un puerto serie.")
            return
        try:
            baud = int(self.baud_var.get())
        except ValueError:
            self.messagebox.showwarning("Baudios", "Velocidad inválida.")
            return
        self._stop_source(None)
        src = SerialSource(port, baud, self.q)
        try:
            src.open()
        except Exception as e:
            hint = ""
            if isinstance(e, PermissionError) or "Permission" in str(e):
                hint = ("\n\nEn Linux, agregue su usuario al grupo dialout y vuelva a iniciar sesión:\n"
                        "    sudo usermod -aG dialout $USER")
            elif "busy" in str(e).lower() or "exclusive" in str(e).lower():
                hint = "\n\nOtro programa tiene el puerto abierto: ciérrelo e intente de nuevo."
            self.messagebox.showerror("No se pudo abrir el puerto", f"{port}: {e}{hint}")
            return
        self.source = src
        src.start()
        self.mon.ignore_next_error = True
        self.mon.last_ts = time.time()
        self._set_mode("serial", f"Conectado · {port}")
        self._status(f"Leyendo {port} a {baud} baud")
        self._log_event(self.mon.add_event(time.time(), "info", "CONEXIÓN", f"Puerto {port} abierto a {baud} baud"))

    def _toggle_sim(self):
        if self.mode == "sim":
            self._stop_source("Simulación detenida")
        else:
            self._start_sim()

    def _start_sim(self):
        self._stop_source(None)
        self.source = SimSource(self.q, self.args.sim_period)
        self.source.start()
        self.mon.last_ts = time.time()
        self._set_mode("sim", "Simulación (sin placa)")
        self._status(f"Simulación: un ciclo cada {self.args.sim_period:g} s")
        self._log_event(self.mon.add_event(time.time(), "info", "SIMULACIÓN",
                                           "Datos generados por el simulador, no por la placa"))

    def _stop_source(self, reason):
        if self.source:
            self.source.stop()
            self.source = None
        self.replay.clear()
        if reason and self.mode != "idle":
            self._log_event(self.mon.add_event(time.time(), "info", "DESCONEXIÓN", reason))
        self._set_mode("idle")

    def _ask_replay(self):
        path = self.filedialog.askopenfilename(
            title="Abrir registro", initialdir=self._log_dir(),
            filetypes=[("Registros", "*.log *.txt"), ("Todos", "*")])
        if path:
            self._load_replay(path)

    def _load_replay(self, path):
        self._stop_source(None)
        try:
            lines = read_log_lines(path)
        except OSError as e:
            self.messagebox.showerror("Abrir registro", str(e))
            return
        self._clear(ask=False)
        self.replay.extend(lines)
        self._set_mode("replay", "Reproduciendo registro")
        self.replay_name = os.path.basename(path)
        self._status(f"{len(lines)} líneas en {path}")

    # ------------------------------------------------------------------ grabación
    def _log_dir(self):
        return os.path.expanduser(self.args.record or "~/LTC2984_registros")

    def _toggle_record(self):
        if self.rec.active:
            self.rec.stop()
            self.btn_rec.configure(text="●  Grabar", style="Rec.TButton")
            self.rec_label.configure(text="")
            self._status("Grabación detenida")
            return
        d = self._log_dir()
        os.makedirs(d, exist_ok=True)
        path = self.filedialog.asksaveasfilename(
            title="Nombre base de la grabación", initialdir=d,
            initialfile="ltc2984_" + time.strftime("%Y%m%d_%H%M%S"))
        if path:
            self._start_recording(re.sub(r"(_raw)?\.(log|csv|txt)$", "", path))

    def _start_recording(self, base):
        try:
            self.rec.start(base)
        except OSError as e:
            self.messagebox.showerror("Grabar", str(e))
            return
        self.btn_rec.configure(text="■  Grabando", style="RecOn.TButton")
        self.rec_label.configure(text=f"Grabando en {base}_raw.log · _temperaturas.csv · _eventos.csv")

    # ------------------------------------------------------------------ bucle
    def _poll(self):
        n = 0
        try:
            while n < 400:
                item = self.q.get_nowait()
                n += 1
                if item[0] == "line":
                    if self.mode in ("serial", "sim"):
                        self._handle_line(item[1], item[2])
                elif item[0] == "closed":
                    self.source = None
                    self._log_event(self.mon.add_event(time.time(), "critical", "DESCONEXIÓN", item[1]))
                    self._set_mode("idle")
                    self._status(item[1])
        except queue.Empty:
            pass
        if self.mode == "replay":
            for _ in range(min(600, len(self.replay))):
                ts, line = self.replay.popleft()
                self._handle_line(ts, line)
            if not self.replay:
                self._set_mode("idle", f"Registro: {getattr(self, 'replay_name', '')}")
                self._mark_chart()
                self._on_tab()
        self._flush()
        self.root.after(80, self._poll)

    def _flush(self):
        """Redibuja una sola vez por lote lo que cambió (clave al reproducir registros)."""
        d, self.dirty = self.dirty, set()
        if "temps" in d and self.mon.temp:
            self._render_temps()
        if "regs" in d:
            self._render_regs()
            self._render_detail()
        if d:
            self._render_kpis()

    def _tick(self):
        now = time.time()
        live = self.mode in ("serial", "sim")
        m = self.mon
        if live and m.last_ts:
            age = now - m.last_ts
            lvl = "good" if age < STALE_WARN_S else ("warning" if age < STALE_CRIT_S else "critical")
            per = f"ciclo medio {m.period:.1f} s" if m.period else "esperando tramas…"
            self._set_kpi(self.k["age"], f"{age:.0f} s", per, lvl)
            ev = m.check_stale(now)
            if ev:
                self._log_event(ev)
        elif m.last_ts:
            self._set_kpi(self.k["age"], time.strftime("%H:%M:%S", time.localtime(m.last_ts)),
                          "hora de la última trama", None)
        else:
            self._set_kpi(self.k["age"], "—", "sin tramas", None)
        if self.chart_dirty and self._chart_visible():
            self._redraw_chart()
        self.root.after(1000, self._tick)

    def _handle_line(self, ts, line):
        self.rec.raw(ts, line)
        res = self.mon.feed(line, ts)
        if res is None:
            return
        self._console(ts, line, res.error, ignored=res.error.startswith("línea parcial"))
        fr = res.frame
        if isinstance(fr, TempFrame):
            self.rec.temp(ts, fr)
            for key in TEMP_KEYS:
                t = fr.values[key][0]
                self.tiles[key].hist.append(t if temp_valid(t) else float("nan"))
            self.dirty.add("temps")
            self._mark_chart()
        elif isinstance(fr, SanFrame):
            if self.follow_seu.get() and self.mon.new_now and not self.mon.comm_suspect:
                self.selected_reg = sorted(self.mon.new_now, key=REG_NAMES.index)[0]
            self.dirty.add("regs")
        elif isinstance(fr, SeuFrame):
            self.dirty.add("regs")
            self._mark_chart()
        for e in res.events:
            self._log_event(e)
        self.dirty.add("kpis")

    # ------------------------------------------------------------------ render
    def _render_kpis(self):
        m = self.mon
        self._set_kpi(self.k["cyc"], str(m.last_cyc) if m.last_cyc is not None else "—",
                      f"{m.resets} reinicios · {m.lost_cycles} perdidos",
                      "warning" if (m.resets or m.lost_cycles) else None)
        if m.temp:
            self._set_kpi(self.k["ref"], "Timeout" if m.ref_timeout_now else "Responde",
                          f"{m.ref_timeouts} timeouts en la sesión",
                          "critical" if m.ref_timeout_now else "good")
            self._set_kpi(self.k["dut"], "Timeout" if m.dut_timeout_now else "Responde",
                          f"{m.dut_timeouts} timeouts en la sesión",
                          "critical" if m.dut_timeout_now else "good")
        if m.san:
            rw = m.san.rw
            txt, lvl, sub = {1: ("Verificada", "good", "reescrita y releída"),
                             0: ("Falló", "critical", "relectura distinta"),
                             -1: ("Omitida", "warning", "conversión sin terminar")}[rw]
            if m.comm_suspect:
                sub = "¿pérdida de SPI?"
            self._set_kpi(self.k["rw"], txt, sub, lvl)
        self._set_kpi(self.k["seu"], str(m.events_total),
                      f"{m.fw_total} ciclos alterados (fw)",
                      "serious" if m.new_now and not m.comm_suspect else None)
        self._set_kpi(self.k["rwfail"], str(m.fw_rwfail),
                      f"{m.rw_fail_events} en sesión · {m.comm_loss_events} sosp. SPI",
                      "critical" if m.fw_rwfail else ("good" if m.san else None))
        tot = m.n_frames + m.n_errors
        self._set_kpi(self.k["err"], f"{m.n_errors} errores",
                      f"{m.n_frames} tramas" + (f" · {100 * m.n_errors / tot:.2f} %" if tot else ""),
                      ("warning" if m.n_errors else "good") if tot else None)
        sev = {}
        for e in m.events:
            sev[e.severity] = sev.get(e.severity, 0) + 1
        parts = [f"{len(m.events)} eventos"] + [f"{sev[s]} {SEV_LABEL[s].lower()}"
                                               for s in ("critical", "serious", "warning") if sev.get(s)]
        self.ev_summary.configure(text=" · ".join(parts), fg=TEXT if m.events else MUTED)

    def _render_temps(self):
        m = self.mon
        fr = m.temp
        ref_t, _ = fr.values["C0_CH4"]
        for key in TEMP_KEYS:
            t, fault = fr.values[key]
            tile = self.tiles[key]
            lvl, label, bits = classify_temp(t, fault)
            ok = temp_valid(t)
            tile.val.configure(text=f"{t:.2f} °C" if ok else "—", fg=TEXT if ok else MUTED)
            tile.icon.configure(text=ICON[lvl], fg=STATUS[lvl])
            tile.state.configure(text=label)
            tile.fault.configure(text=f"0x{fault:02X}")
            tile.strip.configure(bg=STATUS[lvl])
            if key == "C0_CH4":
                tile.delta.configure(text="referencia")
            elif ok and temp_valid(ref_t):
                tile.delta.configure(text=f"Δ REF {t - ref_t:+.2f} °C")
            else:
                tile.delta.configure(text="Δ REF —")
            tile.tip = (f"Ciclo {fr.cyc} · byte de fallo 0x{fault:02X}\n"
                        + "\n".join(f"• {b}" for b in bits))
            self._draw_spark(tile)

    def _draw_spark(self, tile):
        c = tile.spark
        c.delete("all")
        w, h = c.winfo_width(), c.winfo_height()
        vals = [(i, v) for i, v in enumerate(tile.hist) if not math.isnan(v)]
        if w < 10 or len(vals) < 2:
            return
        lo = min(v for _, v in vals)
        hi = max(v for _, v in vals)
        span = max(hi - lo, 0.05)
        n = tile.hist.maxlen

        plot_w = w - 44

        def xy(i, v):
            return (2 + (plot_w - 6) * (i + n - len(tile.hist)) / (n - 1),
                    h - 4 - (h - 8) * (v - lo) / span)

        seg = []
        for i, v in enumerate(tile.hist):
            if math.isnan(v):
                if len(seg) >= 4:
                    c.create_line(*seg, fill=SERIES[0], width=2, capstyle="round", joinstyle="round")
                seg = []
            else:
                seg += xy(i, v)
        if len(seg) >= 4:
            c.create_line(*seg, fill=SERIES[0], width=2, capstyle="round", joinstyle="round")
        x, y = xy(*vals[-1])
        c.create_oval(x - 3, y - 3, x + 3, y + 3, fill=SERIES[0], outline=SURFACE2, width=2)
        c.create_text(w, 1, text=f"{hi:.2f}", anchor="ne", fill=MUTED, font=self.F["small"])
        c.create_text(w, h, text=f"{lo:.2f}", anchor="se", fill=MUTED, font=self.F["small"])

    def _reg_state(self, r):
        m = self.mon
        if m.san is None:
            return "neutral", "Sin datos"
        if r in m.flagged:
            if m.comm_suspect:
                return "critical", "¿SPI?"
            if r in m.persistent:
                return "serious", "Persiste"
            return "critical", "SEU"
        return "good", "OK"

    def _render_regs(self):
        m = self.mon
        for r in REG_NAMES:
            cell = self.cells[r]
            lvl, label = self._reg_state(r)
            v = m.san.regs[r] if m.san else None
            cell.val.configure(text=f"0x{v:08X}" if v is not None else "—")
            cell.icon.configure(text=ICON[lvl], fg=STATUS[lvl])
            cell.state.configure(text=label)
            cell.strip.configure(bg=STATUS[lvl] if m.san else BORDER)
            fw, ev = m.fw_counts.get(r, 0), m.ev_counts.get(r, 0)
            cell.cnt.configure(text=f"SEU {ev}" if (ev or fw) else "", fg=TEXT)
            cell.tip = (f"{r} · 0x{reg_addr(r):03X}\nSEU detectados en la sesión: {ev}\n"
                        f"Ciclos alterados (contador del firmware): {fw}")
            cell.configure(highlightbackground=ACCENT if r == self.selected_reg else SURFACE2)

    def _select_reg(self, r):
        self.selected_reg = r
        self.follow_seu.set(False)
        self._render_regs()
        self._render_detail()

    def _render_detail(self):
        tk = self.tk
        d = self.detail
        r = self.selected_reg
        m = self.mon
        gold = golden(r)
        read = m.san.regs[r] if m.san else None
        lvl, label = self._reg_state(r)
        cyc_txt = (f"Dirección 0x{reg_addr(r):03X}–0x{reg_addr(r) + 3:03X} · ciclo "
                   f"{m.san.cyc if m.san else '—'}")
        key = (r, read, lvl, label, m.ev_counts[r], m.fw_counts.get(r, 0),
               tuple(sorted(m.bit_hist[r].items())))
        if key == getattr(self, "_detail_key", None):
            self._detail_cyc.configure(text=cyc_txt)   # solo cambió el ciclo
            return
        self._detail_key = key
        for w in d.winfo_children():
            w.destroy()

        hdr = tk.Frame(d, bg=SURFACE)
        hdr.pack(fill="x")
        name = "Máscara de conversión múltiple" if r == "MASK" else f"Asignación de canal {r}"
        self._label(hdr, name, "big").pack(side="left")
        b = tk.Frame(hdr, bg=SURFACE)
        b.pack(side="right")
        self._label(b, ICON[lvl], "body", STATUS[lvl]).pack(side="left")
        self._label(b, label, "body").pack(side="left", padx=(4, 0))
        self._detail_cyc = self._label(d, cyc_txt, "small", MUTED, anchor="w")
        self._detail_cyc.pack(fill="x")

        xor = (read ^ gold) if read is not None else None
        bits = flipped_bits(read, gold) if read is not None else []

        # Mapa de bits (leído / copia maestra, con el valor hexadecimal a la derecha)
        g = tk.Frame(d, bg=SURFACE)
        g.pack(fill="x", pady=(8, 0))
        cells = [("Leído", f"0x{read:08X}" if read is not None else "—"),
                 ("Maestra", f"0x{gold:08X}"),
                 ("XOR", f"0x{xor:08X}" if xor is not None else "—"),
                 ("Bits invertidos", ", ".join(str(x) for x in bits) if bits else "ninguno")]
        for i, (k, v) in enumerate(cells):
            self._label(g, k, "small", MUTED).grid(row=i // 2, column=2 * (i % 2), sticky="w",
                                                   padx=(0 if i % 2 == 0 else 24, 8))
            self._label(g, v, "mono").grid(row=i // 2, column=2 * (i % 2) + 1, sticky="w")
        cw = tk.Canvas(d, width=300, height=74, bg=SURFACE, highlightthickness=0)
        cw.pack(fill="x", pady=(6, 2))
        cw.bind("<Configure>", lambda e: self._draw_bits(cw, read, gold))
        self._draw_bits(cw, read, gold)

        # Campos decodificados
        t = tk.Frame(d, bg=SURFACE)
        t.pack(fill="x", pady=(2, 4))
        for j, h in enumerate(("Campo", "Leído", "Copia maestra", "")):
            self._label(t, h, "smallb", MUTED).grid(row=0, column=j, sticky="w", padx=(0, 12), pady=(0, 3))
        fg_ = decode_reg(r, gold)
        fr_ = decode_reg(r, read) if read is not None else [(k, "—") for k, _ in fg_]
        names = [k for k, _ in fr_] if len(fr_) >= len(fg_) else [k for k, _ in fg_]
        dr, dg = dict(fr_), dict(fg_)
        for i, k in enumerate(names, start=1):
            a, b_ = dr.get(k, "—"), dg.get(k, "—")
            diff = read is not None and a != b_
            self._label(t, k, "small", MUTED).grid(row=i, column=0, sticky="w", padx=(0, 12))
            self._label(t, a, "small", wraplength=170, justify="left").grid(row=i, column=1, sticky="w", padx=(0, 12))
            self._label(t, b_, "small", wraplength=170, justify="left").grid(row=i, column=2, sticky="w", padx=(0, 12))
            if diff:
                self._label(t, "✖ distinto", "small", STATUS["critical"]).grid(row=i, column=3, sticky="w")

        hist = m.bit_hist[r]
        htxt = ", ".join(f"b{b}×{n}" for b, n in sorted(hist.items(), key=lambda x: -x[0])) or "ninguno"
        self._label(d, f"SEU en la sesión: {m.ev_counts[r]}  ·  ciclos alterados (fw): "
                       f"{m.fw_counts.get(r, 0)}  ·  bits afectados: {htxt}", "small", MUTED,
                    anchor="w", wraplength=480, justify="left").pack(fill="x", pady=(2, 0))

    def _draw_bits(self, c, read, gold):
        c.delete("all")
        w = max(c.winfo_width(), 300)
        label_w, hex_w, gap_n = 54, 4, 4
        box = max(7, min(14, (w - label_w - hex_w - 7 * gap_n) // 32 - 2))
        step = box + 2
        x0 = label_w

        def bx(i):  # i = 31..0
            k = 31 - i
            return x0 + k * step + (k // 4) * gap_n

        for i in (31, 27, 23, 19, 15, 11, 7, 3, 0):
            c.create_text(bx(i) + box / 2, 5, text=str(i), fill=MUTED, font=self.F["small"])
        diff = (read ^ gold) if read is not None else 0
        for row, (name, val) in enumerate((("Leído", read), ("Maestra", gold))):
            y = 14 + row * (box + 8)
            c.create_text(0, y + box / 2, text=name, anchor="w", fill=MUTED, font=self.F["small"])
            for i in range(31, -1, -1):
                x = bx(i)
                if val is None:
                    c.create_rectangle(x, y, x + box, y + box, outline=BORDER, fill=SURFACE)
                    continue
                on = (val >> i) & 1
                flip = (diff >> i) & 1
                fill = TEXT if on else SURFACE2
                if flip and row == 0:
                    fill = STATUS["critical"]
                c.create_rectangle(x, y, x + box, y + box, fill=fill,
                                   outline=STATUS["critical"] if flip else BORDER)
        y = 14 + 2 * (box + 8) + 2
        items = [(TEXT, BORDER, "bit en 1"), (SURFACE2, BORDER, "bit en 0"),
                 (STATUS["critical"], STATUS["critical"], "✖ invertido respecto de la maestra")]
        x = x0
        for fill, outline, txt in items:
            c.create_rectangle(x, y, x + 9, y + 9, fill=fill, outline=outline)
            tid = c.create_text(x + 14, y + 4, text=txt, anchor="w", fill=MUTED, font=self.F["small"])
            x = c.bbox(tid)[2] + 16
        c.configure(height=y + 14)

    # ---- eventos y consola ----
    def _event_visible(self, e: Event) -> bool:
        f = self.ev_filter.get()
        if f == "Solo SEU":
            return e.kind == "SEU"
        if f == "Aviso o más grave":
            return SEVERITY_ORDER[e.severity] >= SEVERITY_ORDER["warning"]
        if f == "Crítico":
            return e.severity == "critical"
        return True

    def _insert_event(self, e: Event, idx: int):
        vals = (time.strftime("%H:%M:%S", time.localtime(e.ts)),
                "" if e.cyc is None else e.cyc,
                f"{ICON[e.severity]} {SEV_LABEL[e.severity]}", e.kind, e.reg,
                "" if e.read is None else f"0x{e.read:08X}",
                "" if e.gold is None else f"0x{e.gold:08X}",
                " ".join(str(b) for b in e.bits), e.detail)
        self.tree.insert("", 0, iid=str(idx), values=vals, tags=(e.severity,))
        self.tree_rows += 1
        if self.tree_rows > 5000:
            kids = self.tree.get_children()
            self.tree.delete(*kids[4000:])
            self.tree_rows = 4000

    def _log_event(self, e: Event):
        self.rec.event(e)
        if self._event_visible(e):
            self._insert_event(e, e.idx)
        if e.severity in ("critical", "serious") and e.kind != "SEU":
            self._status(f"{e.kind}: {e.detail}")
        self.dirty.add("kpis")

    def _rebuild_tree(self):
        self.tree.delete(*self.tree.get_children())
        self.tree_rows = 0
        for i, e in enumerate(self.mon.events[-5000:], start=max(0, len(self.mon.events) - 5000)):
            if self._event_visible(e):
                self._insert_event(e, i)

    def _on_tree_double(self, _e):
        sel = self.tree.selection()
        if not sel:
            return
        e = self.mon.events[int(sel[0])]
        if e.reg:
            self._select_reg(e.reg)
            self.nb.select(self.tab_panel)

    def _export_events(self):
        path = self.filedialog.asksaveasfilename(
            title="Exportar eventos", initialdir=self._log_dir(), defaultextension=".csv",
            initialfile="eventos_" + time.strftime("%Y%m%d_%H%M%S") + ".csv",
            filetypes=[("CSV", "*.csv")])
        if not path:
            return
        with open(path, "w", newline="", encoding="utf-8") as fh:
            w = csv.writer(fh)
            w.writerow(["hora_pc", "ciclo", "severidad", "tipo", "registro", "leido",
                        "maestro", "bits", "detalle"])
            for e in self.mon.events:
                w.writerow(event_row(e))
        self._status(f"{len(self.mon.events)} eventos exportados a {path}")

    def _console(self, ts, line, error, ignored=False):
        c = self.console
        c.configure(state="normal")
        c.insert("end", time.strftime("%H:%M:%S ", time.localtime(ts)), "ts")
        kind, sep, rest = line.partition("|")
        if error:
            c.insert("end", line + "\n", "note" if ignored else "err")
            c.insert("end", f"         ↳ {error}\n", "note" if ignored else "err")
        elif sep:
            c.insert("end", kind, "kind")
            c.insert("end", "|" + rest + "\n")
        else:
            c.insert("end", line + "\n")
        self.console_lines += 1
        if self.console_lines > 3000:
            c.delete("1.0", "1000.0")
            self.console_lines -= 1000
        c.configure(state="disabled")
        if self.autoscroll.get():
            c.see("end")

    # ---- gráficos ----
    def _mark_chart(self):
        self.chart_dirty = True

    def _chart_visible(self):
        return self.fig is not None and self.nb.select() == str(self.tab_chart)

    def _on_tab(self):
        if self._chart_visible() and self.chart_dirty:
            self._redraw_chart()

    def _style_ax(self, ax, title, ylabel):
        ax.set_facecolor(SURFACE)
        for s in ("top", "right", "left"):
            ax.spines[s].set_visible(False)
        ax.spines["bottom"].set_color(AXIS)
        ax.tick_params(colors=MUTED, labelsize=9, length=0, pad=6)
        ax.grid(True, axis="y", color=BORDER, linewidth=0.7)
        ax.set_axisbelow(True)
        ax.set_title(title, loc="left", color=TEXT, fontsize=11, fontweight="bold", pad=10)
        ax.set_ylabel(ylabel, color=MUTED, fontsize=9)

    def _legend(self, ax):
        ax.legend(loc="lower right", bbox_to_anchor=(1.0, 1.0), ncol=4, frameon=False,
                  fontsize=9, labelcolor=TEXT, handlelength=1.6, borderaxespad=0.2)

    def _redraw_chart(self):
        if self.fig is None:
            return
        self.chart_dirty = False
        w = self.canvas.get_tk_widget()
        ww, wh = w.winfo_width(), w.winfo_height()
        if ww > 10 and wh > 10 and (abs(self.fig.bbox.width - ww) > 2 or abs(self.fig.bbox.height - wh) > 2):
            # Con escalado de pantalla distinto de 96 dpi, matplotlib puede quedar más
            # grande que el widget: se ajusta el tamaño en pulgadas al tamaño real.
            self.fig.set_size_inches(ww / self.fig.dpi, wh / self.fig.dpi, forward=False)
        m = self.mon
        n = self.CHART_WINDOWS.get(self.win_var.get(), 500)
        sl = slice(-n, None) if n else slice(None)
        cyc = m.h_cyc[sl]
        ax, ax2 = self.ax_t, self.ax_s
        ax.clear()
        ax2.clear()
        self._style_ax(ax, "Temperatura", "°C")
        self._style_ax(ax2, "SEU acumulados", "cantidad")
        ax2.set_xlabel("ciclo", color=MUTED, fontsize=9)
        if not cyc:
            ax.text(0.5, 0.5, "Sin datos todavía", transform=ax.transAxes, ha="center",
                    va="center", color=MUTED, fontsize=11)
            self._view = None
            self.canvas.draw_idle()
            return
        ax.fill_between(cyc, m.h_min[sl], m.h_max[sl], color=SERIES[1], alpha=0.16,
                        linewidth=0, label="DUT mín–máx")
        ax.plot(cyc, m.h_mean[sl], color=SERIES[1], lw=2, label="DUT promedio (9 canales)")
        ax.plot(cyc, m.h_ref[sl], color=SERIES[0], lw=2, label="REF · CH4")
        hl = self.hl_var.get()
        hl_vals = None
        if hl != "Ninguno":
            hl_vals = m.h_ch[int(hl[2:])][sl]
            ax.plot(cyc, hl_vals, color=SERIES[2], lw=2, label=f"DUT · {hl}")
        self._legend(ax)

        lo = cyc[0]
        i0 = bisect.bisect_left(m.s_cyc, lo) if m.s_cyc and m.s_cyc[-1] >= lo else len(m.s_cyc)
        scyc, sev, sfw = m.s_cyc[i0:], m.s_ev[i0:], m.s_fw[i0:]
        if scyc and m.resets == 0:
            ax2.step(scyc, sfw, where="post", color=SERIES[1], lw=2,
                     label="Ciclos con registro alterado (firmware)")
        elif scyc:
            ax2.plot(scyc, sfw, ".", color=SERIES[1], ms=3,
                     label="Ciclos con registro alterado (firmware)")
        if scyc:
            ax2.step(scyc, sev, where="post", color=SERIES[0], lw=2,
                     label="SEU detectados (sesión)")
            self._legend(ax2)
        ax2.set_ylim(bottom=0)
        ax2.yaxis.set_major_locator(MaxNLocator(integer=True))
        ax.set_xlim(cyc[0], cyc[-1] if cyc[-1] > cyc[0] else cyc[0] + 1)

        self._view = dict(cyc=cyc, ref=m.h_ref[sl], mean=m.h_mean[sl], mn=m.h_min[sl],
                          mx=m.h_max[sl], hl=hl, hl_vals=hl_vals, scyc=scyc, sev=sev, sfw=sfw)
        self._vlines = [a.axvline(cyc[0], color=MUTED, lw=1, visible=False) for a in (ax, ax2)]
        self._ann = ax.annotate("", xy=(0, 0), xycoords="data", xytext=(14, -10),
                                textcoords="offset points", va="top", fontsize=9,
                                family="monospace", color=TEXT, visible=False,
                                bbox=dict(boxstyle="round,pad=0.6", fc=SURFACE2, ec=BORDER))
        self.canvas.draw_idle()

    def _hide_hover(self):
        if self._view:
            for v in self._vlines:
                v.set_visible(False)
            self._ann.set_visible(False)
            self.canvas.draw_idle()

    def _on_hover(self, ev):
        v = self._view
        if not v or ev.inaxes not in (self.ax_t, self.ax_s) or ev.xdata is None:
            self._hide_hover()
            return
        cyc = v["cyc"]
        i = bisect.bisect_left(cyc, ev.xdata)
        if i >= len(cyc) or (i > 0 and ev.xdata - cyc[i - 1] < cyc[i] - ev.xdata):
            i -= 1
        i = max(0, min(i, len(cyc) - 1))
        c = cyc[i]

        def f(x):
            return "   —   " if math.isnan(x) else f"{x:7.2f}"
        lines = [f"Ciclo {c}",
                 f"REF      {f(v['ref'][i])} °C",
                 f"DUT prom {f(v['mean'][i])} °C",
                 f"DUT mín  {f(v['mn'][i])} °C",
                 f"DUT máx  {f(v['mx'][i])} °C"]
        if v["hl_vals"] is not None:
            lines.append(f"DUT {v['hl']:<5}{f(v['hl_vals'][i])} °C")
        if v["scyc"]:
            j = bisect.bisect_right(v["scyc"], c) - 1
            if j >= 0:
                lines += [f"SEU sesión   {v['sev'][j]}", f"ciclos (fw)  {v['sfw'][j]}"]
        for vl in self._vlines:
            vl.set_xdata([c, c])
            vl.set_visible(True)
        top = self.ax_t.get_ylim()[1]
        self._ann.xy = (c, top)
        right = i > len(cyc) * 0.6
        self._ann.set_position((-14 if right else 14, -10))
        self._ann.set_ha("right" if right else "left")
        self._ann.set_text("\n".join(lines))
        self._ann.set_visible(True)
        self.canvas.draw_idle()

    # ------------------------------------------------------------------ varios
    def _set_mode(self, mode, text=None):
        self.mode = mode
        lvl, default = {"idle": ("neutral", "Desconectado"), "serial": ("good", "Conectado"),
                        "sim": ("info", "Simulación"), "replay": ("info", "Reproduciendo")}[mode]
        self.pill_icon.configure(fg=STATUS[lvl])
        self.pill_text.configure(text=text or default)
        self.btn_conn.configure(text="Desconectar" if mode == "serial" else "Conectar")
        self.btn_sim.configure(text="Detener simulación" if mode == "sim" else "Simular")
        self.root.title(f"LTC2984 · Monitor de radiación — {text or default}")

    def _status(self, text):
        self.status.configure(text=text)

    def _clear(self, ask=True):
        if ask and self.mon.events and not self.messagebox.askyesno(
                "Limpiar", "¿Borrar el historial, los eventos y los contadores de la sesión?\n"
                           "(No afecta a los contadores del firmware ni a los archivos grabados.)"):
            return
        self.mon.reset()
        if self.mode in ("serial", "sim"):
            self.mon.last_ts = time.time()
        for t in self.tiles.values():
            t.hist.clear()
            t.val.configure(text="—", fg=MUTED)
            t.state.configure(text="Sin datos")
            t.icon.configure(fg=MUTED, text="●")
            t.fault.configure(text="")
            t.delta.configure(text=" ")
            t.strip.configure(bg=BORDER)
            t.tip = ""
            t.spark.delete("all")
        self.tree.delete(*self.tree.get_children())
        self.tree_rows = 0
        self.console.configure(state="normal")
        self.console.delete("1.0", "end")
        self.console.configure(state="disabled")
        self.console_lines = 0
        for k in self.k.values():
            self._set_kpi(k, "—", " ", None)
        self._render_regs()
        self._render_detail()
        self._render_kpis()
        self._mark_chart()
        self._on_tab()

    def _on_close(self):
        self._stop_source(None)
        self.rec.stop()
        self.root.destroy()


# =============================================================================
# Prueba sin ventana
# =============================================================================

def selftest() -> int:
    ok = True

    def check(cond, msg):
        nonlocal ok
        print(("  ok   " if cond else "  FALLA ") + msg)
        ok &= bool(cond)

    print("Parser (ejemplo del README):")
    fr = parse_frame("SAN|CYC:42|RW:1|FLG:0x100010|" + "|".join(
        f"{r}:0x{(0x78860400 if r == 'CH5' else 0x000AABA8 if r == 'MASK' else golden(r)):08X}"
        for r in REG_NAMES))
    check(isinstance(fr, SanFrame) and fr.cyc == 42 and fr.flg == 0x100010, "trama SAN")
    check(flipped_bits(fr.regs["CH5"], golden("CH5")) == [10], "CH5: bit 10 invertido")
    check(flipped_bits(fr.regs["MASK"], MASK_MULTI) == [8], "MASK: bit 8 invertido")
    check(decode_reg("CH2", CFG_RSENSE)[1][1] == "1000.000 Ω", "decodifica Rsense = 1000 Ω")
    check(decode_reg("CH4", CFG_PT1000)[0][1].endswith("RTD PT-1000"), "decodifica PT-1000")
    check(decode_reg("MASK", MASK_MULTI)[1][1] == "9", "máscara con 9 canales")
    for bad in ("TEMP|CYC:1|C0_CH4:23.5", "SAN|CYC:x", "XYZ|CYC:1", "SEU|CYC:1|CH1"):
        try:
            parse_frame(bad)
            check(False, f"rechaza {bad!r}")
        except FrameError:
            check(True, f"rechaza {bad!r}")

    print("Simulador -> monitor (5000 ciclos):")
    sim = Simulator(seed=1)
    mon = Monitor()
    corrupt = 0
    t = 0.0
    for _ in range(5000):
        for line in sim.step():
            t += 1.0
            try:
                parse_frame(line)
            except FrameError:
                corrupt += 1
            mon.feed(line, t)
    check(mon.n_errors == corrupt, f"errores de trama detectados = {mon.n_errors} (inyectados {corrupt})")
    check(mon.events_total > 0, f"SEU detectados = {mon.events_total}")
    check(mon.resets >= 1, f"reinicios detectados = {mon.resets}")
    check(mon.rw_fail_events >= 1, f"fallos de reescritura = {mon.rw_fail_events}")
    check(mon.dut_timeouts >= 1, f"timeouts del DUT = {mon.dut_timeouts}")
    if mon.fw_counts and mon.last_cyc == sim.cyc:
        check(mon.fw_counts == sim.counts or mon.n_errors > 0, "contadores del firmware al día")
    print("RESULTADO:", "OK" if ok else "FALLA")
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser(description="Monitor de la prueba de radiación del LTC2984")
    ap.add_argument("--port", help="puerto serie (p. ej. /dev/ttyACM0 o COM5)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--sim", action="store_true", help="arrancar con datos simulados")
    ap.add_argument("--sim-period", type=float, default=1.0, help="segundos por ciclo simulado")
    ap.add_argument("--replay", help="reproducir un registro *_raw.log o una captura de terminal")
    ap.add_argument("--record", metavar="CARPETA", help="grabar desde el inicio en esta carpeta")
    ap.add_argument("--selftest", action="store_true", help="probar parser y detección sin ventana")
    args = ap.parse_args()
    if args.selftest:
        sys.exit(selftest())
    run_gui(args)


if __name__ == "__main__":
    main()
