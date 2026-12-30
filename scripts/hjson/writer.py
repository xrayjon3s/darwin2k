"""Writes Hjson with comments."""

import json
import re


class Object:
    """An object: a list of members, comments, and blank lines."""

    def __init__(self):
        self.items = []

    def comment(self, text):
        self.items.append(('comment', text, None, None))

    def blank(self):
        if self.items and self.items[-1][0] != 'blank':
            self.items.append(('blank', None, None, None))

    def set(self, key, value, comment=None):
        self.items.append(('member', key, value, comment))

    def get(self, key):
        for kind, name, value, _ in self.items:
            if kind == 'member' and name == key:
                return value
        return None


class Number(str):
    """A number that is written the way it was in the old file."""


def number(text):
    """Returns `text` as a Number in the syntax of JSON."""
    text = text.lstrip('+')
    sign = '-' if text.startswith('-') else ''
    text = text.lstrip('-')
    if text.startswith('.'):
        text = '0' + text
    text = re.sub(r'\.(?=$|[eE])', '.0', text)
    text = re.sub(r'^0+(?=\d)', '', text)
    json.loads(sign + text)
    return Number(sign + text)


def _scalar(value, is_last):
    if isinstance(value, bool):
        return 'true' if value else 'false'
    if isinstance(value, Number):
        return value
    if isinstance(value, (int, float)):
        return repr(value)
    # Without quotes, a string goes on to the end of the line.
    if (is_last and re.match(r'[A-Za-z_/][\w./-]*$', value)
            and value not in ('true', 'false', 'null')
            and not value.startswith('//')):
        return value
    return json.dumps(value)


def _key(name):
    return name if re.match(r'[\w.-]+$', name) else json.dumps(name)


def _inline(value):
    """Returns the value on one line, or None if that is not possible."""
    if isinstance(value, Object):
        parts = []
        for kind, name, member, comment in value.items:
            if kind == 'blank':
                continue
            if kind == 'comment' or comment:
                return None
            text = _inline(member)
            if text is None:
                return None
            parts.append('%s: %s' % (_key(name), text))
        return '{%s}' % ', '.join(parts)
    if isinstance(value, list):
        parts = [_inline(v) for v in value]
        return None if None in parts else '[%s]' % ', '.join(parts)
    return _scalar(value, False)


def _write_value(value, indent, width, comment, out):
    """Appends the value to the last line of `out`."""
    tail = '  # ' + comment if comment else ''
    if not isinstance(value, (Object, list)):
        out[-1] += _scalar(value, not comment) + tail
        return
    text = _inline(value)
    is_short = isinstance(value, list) or len(value.items) <= 5
    if text is not None and is_short and len(out[-1]) + len(text) <= width:
        out[-1] += text + tail
        return
    brackets = '{}' if isinstance(value, Object) else '[]'
    out[-1] += brackets[0] + tail
    if isinstance(value, Object):
        _write_members(value, indent + 2, width, out)
    else:
        for element in value:
            out.append(' ' * (indent + 2))
            _write_value(element, indent + 2, width, None, out)
    out.append(' ' * indent + brackets[1])


def _write_members(value, indent, width, out):
    items = list(value.items)
    while items and items[-1][0] == 'blank':
        items.pop()
    for kind, name, member, comment in items:
        if kind == 'blank':
            out.append('')
        elif kind == 'comment':
            out.append((' ' * indent + '# ' + name).rstrip())
        else:
            out.append(' ' * indent + _key(name) + ': ')
            _write_value(member, indent, width, comment, out)


def write(root, width=80):
    """Returns the Hjson text of a file with the members of `root`."""
    out = []
    _write_members(root, 0, width, out)
    return '\n'.join(out) + '\n'
