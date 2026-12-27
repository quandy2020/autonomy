#!/usr/bin/env python3
"""Minimal SVG primitives for the schematic figures in this manual.

The house style is one page of paper: white ground, one-pixel rules, monospace
for anything that is a name in the code, sans-serif for prose. No gradients, no
rounded cards, no drop shadows — if a figure needs emphasis it gets a thicker
rule or a filled corner, not a colour block.
"""

from __future__ import annotations

import math

SANS = "'PingFang SC', 'Noto Sans SC', 'Microsoft YaHei', sans-serif"
MONO = "ui-monospace, 'SFMono-Regular', Menlo, Consolas, monospace"
INK = '#22292f'
MUTED = '#6b7680'
RULE = '#9aa4ad'
THIN = '#c9d0d6'
PAPER = '#ffffff'


def esc(text: str) -> str:
    return text.replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;')


def text(x, y, s, size=18, fill=INK, family=SANS, anchor='start', weight='400', opacity=1.0):
    return (f'<text x="{x}" y="{y}" font-family="{family}" font-size="{size}" fill="{fill}" '
            f'fill-opacity="{opacity}" text-anchor="{anchor}" font-weight="{weight}">{esc(s)}</text>')


def line(x1, y1, x2, y2, color=RULE, width=1.2, dash=None):
    extra = f' stroke-dasharray="{dash}"' if dash else ''
    return (f'<line x1="{x1}" y1="{y1}" x2="{x2}" y2="{y2}" stroke="{color}" '
            f'stroke-width="{width}"{extra}/>')


def box(x, y, w, h, color=INK, width=1.2, fill='none', dash=None):
    extra = f' stroke-dasharray="{dash}"' if dash else ''
    return (f'<rect x="{x}" y="{y}" width="{w}" height="{h}" fill="{fill}" stroke="{color}" '
            f'stroke-width="{width}"{extra}/>')


def arrow(x1, y1, x2, y2, color=INK, width=1.4):
    angle = math.atan2(y2 - y1, x2 - x1)
    size = 9
    ax1 = x2 - size * math.cos(angle - math.pi / 7)
    ay1 = y2 - size * math.sin(angle - math.pi / 7)
    ax2 = x2 - size * math.cos(angle + math.pi / 7)
    ay2 = y2 - size * math.sin(angle + math.pi / 7)
    return (line(x1, y1, x2, y2, color, width) +
            f'<path d="M{x2} {y2} L{ax1:.1f} {ay1:.1f} L{ax2:.1f} {ay2:.1f} Z" fill="{color}"/>')


def dot(cx, cy, r=12, label=None):
    out = [f'<circle cx="{cx}" cy="{cy}" r="{r}" fill="{PAPER}" stroke="{INK}" stroke-width="1.2"/>']
    if label:
        out.append(text(cx, cy + 5, label, 15, INK, SANS, 'middle', '600'))
    return ''.join(out)


class Fig:
    """A canvas with the handful of shapes the diagrams actually use."""

    def __init__(self, width: int, height: int):
        self.w, self.h = width, height
        self.parts: list[str] = []

    # -- raw ---------------------------------------------------------------
    def add(self, *chunks):
        self.parts.extend(chunks)
        return self

    # -- text --------------------------------------------------------------
    def head(self, x, y, s, size=22):
        """A line of prose above the diagram proper."""
        self.parts.append(text(x, y, s, size, INK, SANS, 'start', '600'))
        return self

    def note(self, x, y, s, size=17):
        self.parts.append(text(x, y, s, size, MUTED))
        return self

    def key(self, x, y, s, size=19, anchor='start'):
        """An identifier: monospace, ink."""
        self.parts.append(text(x, y, s, size, INK, MONO, anchor))
        return self

    def dim(self, x, y, s, size=17, anchor='start'):
        """A secondary identifier: monospace, grey."""
        self.parts.append(text(x, y, s, size, MUTED, MONO, anchor))
        return self

    # -- shapes ------------------------------------------------------------
    def rule(self, x1, y, x2, color=THIN):
        self.parts.append(line(x1, y, x2, y, color))
        return self

    def vrule(self, x, y1, y2, color=THIN, dash=None):
        self.parts.append(line(x, y1, x, y2, color, 1.2, dash))
        return self

    def frame(self, x, y, w, h, title=None, dash='5 4', size=19):
        self.parts.append(box(x, y, w, h, RULE, 1.0, 'none', dash))
        if title:
            self.parts.append(text(x + 14, y + 28, title, size, INK, SANS, 'start', '600'))
        return self

    def node(self, x, y, w, h, title, subs=(), strong=False, dash=False, sub_size=16):
        self.parts.append(box(x, y, w, h, INK if strong else RULE, 1.6 if strong else 1.1,
                              'none', '4 3' if dash else None))
        self.parts.append(text(x + 14, y + 28, title, 19, INK, MONO, 'start', '600'))
        for i, sub in enumerate(subs):
            self.parts.append(text(x + 14, y + 54 + i * 24, sub, sub_size, MUTED))
        return self

    def arrow(self, x1, y1, x2, y2, label=None, lx=None, ly=None, color=INK):
        self.parts.append(arrow(x1, y1, x2, y2, color))
        if label:
            self.parts.append(text(lx if lx is not None else (x1 + x2) / 2,
                                   ly if ly is not None else (y1 + y2) / 2 - 8,
                                   label, 16, MUTED, MONO))
        return self

    def step(self, cx, cy, n):
        self.parts.append(dot(cx, cy, 12, n))
        return self

    # -- output ------------------------------------------------------------
    def svg(self) -> str:
        head = (f'<svg xmlns="http://www.w3.org/2000/svg" width="{self.w}" height="{self.h}" '
                f'viewBox="0 0 {self.w} {self.h}">')
        ground = f'<rect width="{self.w}" height="{self.h}" fill="{PAPER}"/>'
        return '\n'.join([head, ground, *self.parts, '</svg>']) + '\n'
