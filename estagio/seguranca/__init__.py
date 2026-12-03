"""Segurança em voo.

    envelope.py   Vigia: confere a cada passo se o voo pode continuar; senão levanta Parar (com o tipo de parada)
    pouso.py      como parar: pouso normal, descida às cegas sem Lighthouse, ou corte dos motores
"""
from .envelope import Parar, Vigia
from .pouso import encerrar

__all__ = ["Parar", "Vigia", "encerrar"]
