"""Plan conversational hand cues without a skeleton, assets or a speech model.

plan() returns one decision per cue in time order. At any time, sample() gives
blend weights and directions in the speaker's frame (+X right, +Y up, +Z
forward). A host owns the rest pose, joint limits and contact constraints.
"""
from math import atan2, cos, hypot, isfinite, pi, sin

SIDES = ('left', 'right')
FORMS = ('auto', 'point', 'extent', 'palm', 'handle', 'path', 'landmark', 'beat', 'hold')
OPTIONS = {
    'form': FORMS,
    'purpose': ('inform', 'quiet', 'reason', 'ask', 'offer', 'contrast', 'correct',
                'emphasize', 'repair', 'confirm', 'search'),
    'side': ('auto', *SIDES),
    'locus': ('unknown', *SIDES, 'center'),
    'visibility': ('unknown', 'visible', 'hidden'),
    'knowledge': ('unknown', 'new', 'shared', 'disputed'),
}
FIELDS = ' '.join((*OPTIONS, 'referent', 'feature', 'range', 'emphasis'))
TWO_HANDS = ('extent', 'landmark')


def _number(value, name):
    if isinstance(value, bool) or not isinstance(value, (float, int)) or not isfinite(value):
        raise ValueError(f'{name} must be a finite number')
    return value


def _cue(raw):
    if not isinstance(raw, dict) or raw.get('kind', 'gesture') != 'gesture':
        raise ValueError('Expected a gesture cue')
    extra = raw.keys() - set(('kind at duration ' + FIELDS).split())
    if extra:
        raise ValueError(f'Unknown gesture fields {sorted(extra)}')
    spec = {k: raw.get(k, values[0]) for k, values in OPTIONS.items()}
    for k, values in OPTIONS.items():
        if spec[k] not in values:
            raise ValueError(f'{k} must be one of {values}')
    for k in ('referent', 'feature'):
        text = raw.get(k, '-')
        if not isinstance(text, str) or not text.strip() or len(text) > 48:
            raise ValueError(f'{k} needs 1 to 48 characters')
        spec[k] = ' '.join(text.casefold().split())
    for k, default in [('range', .5), ('emphasis', 0.)]:
        spec[k] = _number(raw.get(k, default), k)
        if not 0 <= spec[k] <= 1:
            raise ValueError(f'{k} must be in [0,1]')
    spec['at'] = _number(raw.get('at'), 'at')
    spec['duration'] = _number(raw.get('duration'), 'duration')
    stop = spec['at'] + spec['duration']
    if spec['at'] < 0 or spec['duration'] < .86 or not isfinite(stop) or stop <= spec['at']:
        raise ValueError('A gesture needs a nonnegative start and at least 0.86 seconds')
    return spec


def _form(cue, known):
    purpose, form = cue['purpose'], cue['form']
    located = cue['visibility'] == 'visible' and cue['locus'] != 'unknown'
    if purpose in ('quiet', 'confirm'):
        return None, 'no new stroke requested'
    if purpose == 'search':
        return 'hold', 'keep an existing reference'
    if form == 'point' and not located:
        return None, 'a point needs a visible target and an established direction'
    if form != 'auto':
        return form, 'explicit form'
    if purpose == 'inform' and (cue['knowledge'] == 'shared' or
                                (known and cue['knowledge'] == 'unknown')):
        return None, 'feature already established'
    if purpose in ('correct', 'contrast', 'repair') and located:
        return 'point', 'revisit a visible reference'
    if purpose == 'reason' and cue['locus'] != 'unknown':
        return 'path', 'trace a direction'
    if purpose == 'emphasize':
        return 'beat', 'independent emphasis'
    return 'palm', 'present an idea'


def plan(cues, *, reserved=(), preferred='right'):
    """Resolve one speaker's cues. Reservations are (side, start, stop) in seconds.

    A hand must be free for the entire cue. Earlier gestures win ties in input
    order. Hold extends the last matching stroke through its own recovery.
    No decision changes the caller's inputs or another speaker's history.
    """
    if preferred not in SIDES:
        raise ValueError('Expected a left or right preference')
    busy = []
    for side, start, stop in reserved:
        if side not in SIDES or not 0 <= _number(start, 'start') < _number(stop, 'stop'):
            raise ValueError('Invalid hand reservation')
        busy.append((side, start, stop))
    decisions, strokes = [], []
    places, mentions = {}, set()
    previous = None
    for index, c in sorted(enumerate(map(_cue, cues)), key=lambda pair: pair[1]['at']):
        ref, detail = c['referent'], c['feature']
        remembered, locus = places.get(ref, (None, 'unknown'))
        if c['locus'] == 'unknown':
            c['locus'] = locus
        form, why = _form(c, (ref, detail) in mentions)
        at, stop = c['at'], c['at'] + c['duration']
        d = dict(index=index, at=at, duration=c['duration'], until=stop, form=form, locus=c['locus'],
                 choice='quiet', reason=why, lead=None, hands={})
        decisions.append(d)
        if not form:
            continue

        def available(side, start):
            return not any(s == side and lo < stop-1e-9 and start < hi-1e-9
                           for s, lo, hi in busy)

        if form == 'hold':
            match = next((p for p in reversed(strokes)
                          if p['until'] + 1e-9 >= at and p['until'] < stop
                          and (ref == '-' or p['referent'] == ref)
                          and (detail == '-' or p['feature'] == detail)
                          and (c['side'] == 'auto' or c['side'] in p['hands'])), None)
            if match is None:
                d['reason'] = 'no matching stroke to extend'
            elif all(available(s, match['until']) for s in match['hands']):
                busy.extend((s, match['until'], stop) for s in match['hands'])
                match['until'] = stop
                d.update(choice='hold', lead=match['lead'], extends=match['index'],
                         reason='retain the existing hand shape')
            else:
                d.update(choice='blocked', reason='hold would cross a reservation')
            continue

        free = [s for s in SIDES if available(s, at)]
        if form in TWO_HANDS and len(free) < 2:
            d.update(choice='blocked', reason='two free hands required')
            continue
        if c['side'] != 'auto':
            free = [s for s in free if s == c['side']]
        if not free:
            d.update(choice='blocked', reason='requested hand unavailable')
            continue

        # The speaker's spatial reference outweighs habit. No forced alternation.
        def score(s):
            return s == c['locus'], s == remembered, s == previous, s == preferred

        lead = max(free, key=score)
        sides = SIDES if form in TWO_HANDS else (lead,)
        d.update(choice='launch', lead=lead, referent=ref, feature=detail,
                 hands={s: _target(c, form, s, lead) for s in sides})
        strokes.append(d)
        busy.extend((s, at, stop) for s in sides)
        previous = lead
        if ref != '-' and form != 'beat':
            places[ref] = lead, c['locus']
            if detail != '-':
                mentions.add((ref, detail))
    return decisions


def _target(c, form, side, lead):
    """Resolve an arm direction, a palm normal and normalized finger demands."""
    sign = 1 if side == 'right' else -1
    offset = sign * {'left': -1, 'right': 1}.get(c['locus'], 0)
    anchor = form == 'landmark' and side != lead
    breadth = c['range']
    scale = .58 + .28*breadth
    if form == 'point':
        scale += .08
    elif form == 'beat' or anchor:
        scale -= .13
    elif form == 'handle':
        scale -= .06
    forward, up = .025 + .63*scale**2, -1 + .38*scale**2
    if form in ('point', 'path', 'landmark') and not anchor:
        ray = form == 'point'
        cross = max(0, -offset)
        outward = .24 + (.16 if ray else .27)*offset - .08*cross
        forward += .18 + .15*cross
        azimuth = atan2(.56*offset - .22, .73 if ray else .55)
        pitch = .02 + .16*breadth + (.17 if form == 'landmark' else 0.)
        roll = -.80 if ray else -.31
        curl, spread = ((.02, .76, .83, .86), .025) if ray else ((.21,)*4, .09)
    elif form == 'handle':
        outward = .30 + .17*offset
        forward += .13
        azimuth, pitch, roll = -.40 + .43*offset, -.16 + .16*breadth, -.83
        curl, spread = (.80, .87, .89, .85), .015
    elif form == 'extent' or anchor:
        width = .20 if anchor else breadth
        if anchor:
            offset = 0
        outward = .25 + .22*width + .09*offset
        azimuth, pitch, roll = -.41 + .61*width + .22*offset, -.08 + .21*width, 0.
        curl, spread = (.10,)*4, .26 + .36*width
    elif form == 'palm':
        outward = .34 + .14*offset
        azimuth = -.28 + .43*offset
        pitch, roll = ((.61 + .15*breadth, -.83) if c['purpose'] == 'correct'
                       else (.04 + .17*breadth, .83 + .26*breadth))
        curl, spread = (.07,)*4, .36 + .34*breadth
    else:  # beat
        outward = .405 + .28*scale**2*breadth
        azimuth, pitch, roll = -.30 + .09*breadth, -.34 + .30*breadth, 0.
        curl, spread = (.32,)*4, .12 + .12*breadth

    length = hypot(outward, up, forward)
    a, b, p, q = sin(azimuth), cos(azimuth), sin(pitch), cos(pitch)
    x, y = cos(roll), sin(roll)
    return dict(upper=(sign*outward/length, up/length, forward/length),
                lower=(sign*a*q, p, b*q), palm=(-sign*(x*b+y*a*p), y*q, x*a-y*b*p),
                curl=curl, spread=spread, emphasis=c['emphasis'] if side == lead else 0.)


def _stroke(target, decision, side, progress):
    """Sweep the leading forearm while keeping its palm perpendicular."""
    form = decision['form']
    if side != decision['lead'] or form not in ('path', 'landmark', 'beat'):
        return target
    if form == 'beat':
        # A single downward accent. Extending the hold cannot replay it.
        angle = .26 * sin(progress*pi)**2

        def turn(v):
            x, y, z = v
            return x, y*cos(angle) - z*sin(angle), y*sin(angle) + z*cos(angle)
    else:
        # Reach near the middle first, then trace toward the named endpoint.
        sweep = {'left': -1, 'right': 1}.get(decision['locus'], 1 if side == 'left' else -1)
        angle = -.68*sweep*(1-progress)

        def turn(v):
            x, y, z = v
            return x*cos(angle) + z*sin(angle), y, z*cos(angle) - x*sin(angle)
    return dict(target, lower=turn(target['lower']), palm=turn(target['palm']))


def sample(decision, time):
    """Sample a planned stroke. Each blend weight runs from rest (0) to target (1)."""
    time = _number(time, 'time')
    if not decision['hands'] or not decision['at'] < time < decision['until']:
        return {}
    t = time - decision['at']
    span = decision['until'] - decision['at']

    def ease(u):
        u = max(0., min(1., u))
        return u*u*u*(10 + u*(-15 + 6*u))

    # Holds move the recovery boundary without slowing down the stroke.
    duration = decision['duration']
    rise = min(.46, duration*.39)
    fall = min(.52, duration*.42)

    def weight(lag):
        return ease((t-lag)/rise) * ease((span-t)/(fall+lag))

    # Carry the accent on the lead fingers. The supporting frame stays quiet.
    accent = ease(t/min(.45, .45*duration)) * ease((min(.85, duration)-t)/.32)
    progress = ease((t - .64*rise) / min(.62, .42*duration))
    return {s: dict(target=_stroke(target, decision, s, progress),
                    upper=weight(0.), lower=weight(.033),
                    wrist=weight(.055), digits=weight(.075),
                    stress=accent*target['emphasis'])
            for s, target in decision['hands'].items()}
