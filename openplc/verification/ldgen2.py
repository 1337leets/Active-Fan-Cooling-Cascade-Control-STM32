"""
ldgen2.py - builds an OpenPLC (classic editor / Beremiz) plc.xml from Ladder (LD) rung definitions.

Rung model
  cond   : contact network. [[('A',False),('B',True)], [('C',False)]]  ->  (A AND NOT B) OR C
           None -> connected straight to the left rail
  blocks : blocks chained in order through EN/ENO. The output of every block is written to a declared
           variable (the only way the translator can resolve the types of intermediate outputs).
  coil   : (variable, storage)  storage: None | 'set' | 'reset'
           with blocks: the OUT of the last block drives the coil (comparison -> coil)
           without blocks: the contact network drives the coil
Execution order: the translator handles outVariables and coils in XML order and calls blocks when needed.
That is why the elements are written in rung order.
"""
from xml.sax.saxutils import escape

STD_PINS = {
    'SUB': ['IN1', 'IN2'], 'DIV': ['IN1', 'IN2'], 'EXPT': ['IN1', 'IN2'],
    'GT': ['IN1', 'IN2'], 'LT': ['IN1', 'IN2'], 'GE': ['IN1', 'IN2'], 'LE': ['IN1', 'IN2'],
    'EQ': ['IN1', 'IN2'], 'NE': ['IN1', 'IN2'], 'MAX': ['IN1', 'IN2'], 'MIN': ['IN1', 'IN2'],
    'LIMIT': ['MN', 'IN', 'MX'], 'SEL': ['G', 'IN0', 'IN1'],
    'MOVE': ['IN'], 'INT_TO_REAL': ['IN'], 'REAL_TO_INT': ['IN'],
    'TIME_TO_REAL': ['IN'], 'REAL_TO_TIME': ['IN'],
}
# Editor library function blocks (verified in plcopen/*.xml)
LIB_FB = {
    'PID': (['AUTO', 'PV', 'SP', 'X0', 'KP', 'TR', 'TD', 'CYCLE'], ['XOUT']),
    'HYSTERESIS': (['XIN1', 'XIN2', 'EPS'], ['Q']),
    'TON': (['IN', 'PT'], ['Q', 'ET']),
}
EXTENSIBLE = {'ADD', 'MUL'}


class B:
    """Block. ins: input sources in pin order (variable name or constant).
    out: variable that receives OUT (standard function). outs: [(pin, variable)] (FB outputs)."""
    def __init__(self, typ, ins, out=None, inst=None, outs=None, noen=False, rail_en=False):
        self.typ, self.ins, self.out, self.inst, self.outs = typ, ins, out, inst, outs or []
        # noen: block drawn without EN/ENO; an input given as None is fed by the rung's contact network
        # rail_en: EN tied straight to the left rail (comparison blocks, rule 5)
        self.noen, self.rail_en = noen, rail_en


class Rung:
    def __init__(self, comment, cond=None, blocks=None, coil=None, coil_pin='OUT'):
        self.comment, self.cond, self.blocks, self.coil = comment, cond, blocks or [], coil
        self.coil_pin = coil_pin


class POU:
    def __init__(self, name, kind, inputs=(), outputs=(), locals_=(), rungs=None, st=None, located=()):
        self.name, self.kind = name, kind              # kind: program | functionBlock
        self.inputs, self.outputs, self.locals = list(inputs), list(outputs), list(locals_)
        self.located = list(located)                   # (name, type, address)
        self.rungs, self.st = rungs, st

    def var_type(self, n):
        for (nm, t, *_ ) in self.inputs + self.outputs + self.locals:
            if nm == n:
                return t
        for (nm, t, _a) in self.located:
            if nm == n:
                return t
        return None


# ----------------------------------------------------------------- helpers
def _w_text(s, minw=50):
    return max(minw, 8 * len(s) + 20)


def _merge(dest, src):
    """Join parallel branches right in front of the target (so the OR is drawn in the right place)."""
    if dest[1] == src[1]:
        return [dest, src]
    xm = dest[0] - 15
    return [dest, (xm, dest[1]), (xm, src[1]), src]


def _pts(dest, src):
    """Connection points, target first and then source (in the order the editor writes them)."""
    if dest[1] == src[1]:
        return [dest, src]
    xm = (dest[0] + src[0]) // 2
    return [dest, (xm, dest[1]), (xm, src[1]), src]


class Emitter:
    def __init__(self, pou, fb_ifaces):
        self.pou, self.fb_ifaces = pou, fb_ifaces
        self.lid = 0
        self.items = []          # (localId, xml)

    def nid(self):
        self.lid += 1
        return self.lid

    @staticmethod
    def conn(ref, pts, formal=None):
        fp = f' formalParameter="{formal}"' if formal else ''
        p = ''.join(f'<position x="{x}" y="{y}"/>' for x, y in pts)
        return f'<connection refLocalId="{ref}"{fp}>{p}</connection>'

    def pins_of(self, b):
        if b.typ in self.fb_ifaces or b.typ in LIB_FB:
            ins, outs = self.fb_ifaces.get(b.typ) or LIB_FB[b.typ]
            if b.noen:
                return list(ins), list(outs)
            return ['EN'] + ins, ['ENO'] + outs
        if b.typ in EXTENSIBLE:
            return ['EN'] + [f'IN{i+1}' for i in range(len(b.ins))], ['ENO', 'OUT']
        return ['EN'] + STD_PINS[b.typ], ['ENO', 'OUT']

    # ------------------------------------------------------------------ rung
    def layout_rung(self, r, y, rail_x_right):
        """Places the rung starting at y and returns (xml list, height used, rightmost x)."""
        out = []
        cid = self.nid()
        out.append((cid, f'<comment localId="{cid}" height="40" width="1000"><position x="40" y="{y}"/>'
                         f'<content><xhtml:p><![CDATA[{r.comment}]]></xhtml:p></content></comment>'))
        yr = y + 80                                   # ana hat
        branches = r.cond if r.cond else [[]]
        nb = len(branches)
        # sol ray
        lrail = self.nid()
        rel = ''.join(f'<connectionPointOut formalParameter=""><relPosition x="10" y="{20+40*b}"/></connectionPointOut>'
                      for b in range(nb))
        out.append((lrail, f'<leftPowerRail localId="{lrail}" height="{40*nb}" width="10">'
                           f'<position x="40" y="{yr-20}"/>{rel}</leftPowerRail>'))
        # kontaklar
        ends = []                                     # last element of each branch: (localId, (x,y))
        maxlen = max(len(br) for br in branches)
        # column width from the longest label in that column
        colx, x = [], 100
        for k in range(maxlen):
            colx.append(x)
            lab = max((len(br[k][0]) for br in branches if len(br) > k), default=0)
            x += max(70, 8 * lab + 30)
        for bi, br in enumerate(branches):
            yb = yr + 40 * bi
            prev, prev_pt = lrail, (50, yb)
            for k, (var, neg) in enumerate(br):
                cx = colx[k]
                c = self.nid()
                out.append((c, f'<contact localId="{c}" height="20" width="30" negated="{"true" if neg else "false"}">'
                               f'<position x="{cx}" y="{yb-10}"/>'
                               f'<connectionPointIn><relPosition x="0" y="10"/>{self.conn(prev, _pts((cx, yb), prev_pt))}</connectionPointIn>'
                               f'<connectionPointOut><relPosition x="30" y="10"/></connectionPointOut>'
                               f'<variable>{escape(var)}</variable></contact>'))
                prev, prev_pt = c, (cx + 30, yb)
            ends.append((prev, prev_pt))
        cursor = x - 40 if maxlen else 70
        bottom = yr + 40 * (nb - 1) + 20

        # bloklar
        en_src = ends                                 # source(s) to connect to EN
        en_formal = None
        last_block = None
        rrail_pts = []                                # (y, source localId, source point, formal)
        for b in r.blocks:
            ipins, opins = self.pins_of(b)
            data_in = ipins if b.noen else ipins[1:]
            assert len(data_in) == len(b.ins), (b.typ, data_in, b.ins)
            in_w = max([_w_text(s) for s in b.ins if s is not None] + [0])
            bw = max(110, 9 * max(len(b.typ), len(b.inst or '')) + 40,
                      max(9 * len(p) for p in data_in + opins) * 2 + 30)
            bx = cursor + in_w + 50
            by = yr - 40
            bh = 40 * max(len(ipins), len(opins)) + 20
            if b.noen:
                by = yr - 40
            blk = self.nid()
            ivars, xml_in = [], []
            for i, pin in enumerate(ipins):
                py = by + 40 * (i + 1)
                src_none = b.noen and b.ins[i] is None
                if (pin == 'EN' and b.rail_en):
                    cs = self.conn(lrail, _merge((bx, py), (50, yr)))
                elif pin == 'EN' or src_none:
                    if en_formal is None:
                        cs = ''.join(self.conn(sid, _merge((bx, py), spt)) for sid, spt in en_src)
                    else:
                        sid, spt = en_src[0]
                        cs = self.conn(sid, _pts((bx, py), spt), en_formal)
                else:
                    src = b.ins[i] if b.noen else b.ins[i - 1]
                    w = _w_text(src)
                    iv = self.nid()
                    ivx = bx - 40 - w
                    ivars.append((iv, f'<inVariable localId="{iv}" height="40" width="{w}" negated="false">'
                                      f'<position x="{ivx}" y="{py-20}"/>'
                                      f'<connectionPointOut><relPosition x="{w}" y="20"/></connectionPointOut>'
                                      f'<expression>{escape(src)}</expression></inVariable>'))
                    cs = self.conn(iv, _pts((bx, py), (bx - 40, py)))
                xml_in.append(f'<variable formalParameter="{pin}"><connectionPointIn><relPosition x="0" y="{40*(i+1)}"/>{cs}</connectionPointIn></variable>')
            xml_out = ''.join(f'<variable formalParameter="{pin}"><connectionPointOut><relPosition x="{bw}" y="{40*(i+1)}"/></connectionPointOut></variable>'
                              for i, pin in enumerate(opins))
            inst = f' instanceName="{b.inst}"' if b.inst else ''
            out.extend(ivars)
            out.append((blk, f'<block localId="{blk}" typeName="{b.typ}"{inst} height="{bh}" width="{bw}">'
                             f'<position x="{bx}" y="{by}"/><inputVariables>{"".join(xml_in)}</inputVariables>'
                             f'<inOutVariables/><outputVariables>{xml_out}</outputVariables></block>'))
            # output variables
            targets = list(b.outs)
            if b.out:
                targets.append(('OUT', b.out))
            ow = 0
            for pin, var in targets:
                i = opins.index(pin)
                py = by + 40 * (i + 1)
                w = _w_text(var)
                ov = self.nid()
                ox = bx + bw + 40
                out.append((ov, f'<outVariable localId="{ov}" height="40" width="{w}" negated="false">'
                                f'<position x="{ox}" y="{py-20}"/>'
                                f'<connectionPointIn><relPosition x="0" y="20"/>{self.conn(blk, _pts((ox, py), (bx+bw, py)), pin)}</connectionPointIn>'
                                f'<expression>{escape(var)}</expression></outVariable>'))
                ow = max(ow, w)
            cursor = bx + bw + 40 + ow
            bottom = max(bottom, by + bh)
            en_src, en_formal = [(blk, (bx + bw, yr))], 'ENO'
            last_block = (blk, bx, bw, by, opins)
            self._last_noen = b.noen

        # bobin
        if r.coil:
            var, storage = r.coil
            st = f' storage="{storage}"' if storage else ''
            if last_block:
                blk, bx, bw, by, opins = last_block
                py = by + 40 * (opins.index(r.coil_pin) + 1)
                cx = max(cursor + 40, bx + bw + 60)
                cs = self.conn(blk, _pts((cx, py), (bx + bw, py)), r.coil_pin)
                if 'ENO' in opins and py != yr:
                    rrail_pts.append((yr, blk, (bx + bw, yr), 'ENO'))
            else:
                py = yr
                cx = cursor + 40
                cs = ''.join(self.conn(sid, _merge((cx, py), spt)) for sid, spt in ends)
            c = self.nid()
            out.append((c, f'<coil localId="{c}" height="20" width="30" negated="false"{st}>'
                           f'<position x="{cx}" y="{py-10}"/>'
                           f'<connectionPointIn><relPosition x="0" y="10"/>{cs}</connectionPointIn>'
                           f'<connectionPointOut><relPosition x="30" y="10"/></connectionPointOut>'
                           f'<variable>{escape(var)}</variable></coil>'))
            rrail_pts.append((py, c, (cx + 30, py), None))
            cursor = cx + 30
        elif last_block and 'ENO' in last_block[4]:
            blk, bx, bw, by, opins = last_block
            rrail_pts.append((yr, blk, (bx + bw, yr), 'ENO'))

        # right rail
        rr = self.nid()
        rrail_pts.sort()
        top = rrail_pts[0][0] - 20
        h = rrail_pts[-1][0] - top + 20
        rx = rail_x_right
        pins = ''.join(f'<connectionPointIn><relPosition x="0" y="{py-top}"/>{self.conn(sid, _pts((rx, py), spt), f)}</connectionPointIn>'
                       for py, sid, spt, f in rrail_pts)
        out.append((rr, f'<rightPowerRail localId="{rr}" height="{h}" width="10"><position x="{rx}" y="{top}"/>{pins}</rightPowerRail>'))
        return out, bottom - y + 30, cursor

    def body(self):
        # pass 1: measure the width
        save = self.lid
        maxx = 0
        y = 20
        for r in self.pou.rungs:
            _, h, right = self.layout_rung(r, y, 2000)
            maxx = max(maxx, right)
            y += h
        self.lid = save
        rx = maxx + 60
        # pass 2: actual placement
        y, xml = 20, []
        for r in self.pou.rungs:
            items, h, _ = self.layout_rung(r, y, rx)
            xml.extend(x for _, x in items)
            y += h
        return '<LD>' + ''.join(xml) + '</LD>'


# ----------------------------------------------------------------- interface / project
def _type_xml(t):
    if t in ('BOOL', 'INT', 'REAL', 'UINT', 'DINT', 'TIME'):
        return f'<{t}/>'
    return f'<derived name="{t}"/>'


def _var_xml(name, t, init=None, addr=None, doc=None):
    a = f' address="{addr}"' if addr else ''
    iv = f'<initialValue><simpleValue value="{init}"/></initialValue>' if init is not None else ''
    d = f'<documentation><xhtml:p><![CDATA[{doc}]]></xhtml:p></documentation>' if doc else ''
    return f'<variable name="{name}"{a}><type>{_type_xml(t)}</type>{iv}{d}</variable>'


def _vars(tag, lst):
    if not lst:
        return ''
    return f'<{tag}>' + ''.join(_var_xml(*v) for v in lst) + f'</{tag}>'


def pou_xml(p, fb_ifaces):
    iface = _vars('inputVars', p.inputs) + _vars('outputVars', p.outputs)
    loc = list(p.locals) + [(n, t, None, a) for (n, t, a) in p.located]
    iface += _vars('localVars', loc)
    if p.st is not None:
        body = f'<ST><xhtml:p><![CDATA[{p.st}]]></xhtml:p></ST>'
    else:
        body = Emitter(p, fb_ifaces).body()
    return (f'<pou name="{p.name}" pouType="{p.kind}"><interface>{iface}</interface>'
            f'<body>{body}</body></pou>')


def project_xml(pous, program, interval='T#100ms'):
    fb_ifaces = {p.name: ([v[0] for v in p.inputs], [v[0] for v in p.outputs])
                 for p in pous if p.kind == 'functionBlock'}
    now = '2026-12-13T18:00:00'
    head = ('<?xml version=\'1.0\' encoding=\'utf-8\'?>\n'
            '<project xmlns:ns1="http://www.plcopen.org/xml/tc6.xsd" xmlns:xhtml="http://www.w3.org/1999/xhtml" '
            'xmlns:xsd="http://www.w3.org/2001/XMLSchema" xmlns="http://www.plcopen.org/xml/tc6_0201">'
            f'<fileHeader companyName="YTU" productName="FanCooling" productVersion="1" creationDateTime="{now}"/>'
            f'<contentHeader name="FanCooling" modificationDateTime="{now}"><coordinateInfo>'
            '<fbd><scaling x="10" y="10"/></fbd><ld><scaling x="10" y="10"/></ld><sfc><scaling x="10" y="10"/></sfc>'
            '</coordinateInfo></contentHeader><types><dataTypes/><pous>')
    body = ''.join(pou_xml(p, fb_ifaces) for p in pous)
    tail = ('</pous></types><instances><configurations><configuration name="Config0"><resource name="Res0">'
            f'<task name="task0" priority="0" interval="{interval}"><pouInstance name="instance0" typeName="{program}"/></task>'
            '</resource></configuration></configurations></instances></project>\n')
    return head + body + tail
