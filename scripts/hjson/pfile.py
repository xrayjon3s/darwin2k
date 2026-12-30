"""Converts parameter files (*.p)."""

import collections
import os
import re

import units
from writer import Number, Object, number

TO_RAD = 0.017453293
OLD_PI = 3.1415


class ConversionError(Exception):
    pass


Variable = collections.namedtuple('Variable', 'type name names value line')
_TOKEN = re.compile(r'''
    (?P<block>/\*.*?\*/) | (?P<line>//[^\n]*) | (?P<newline>\n)
  | (?P<space>[ \t\r\f\v]+) | (?P<section>\#[ \t]*\w+)
  | (?P<statement>(?:int|double|float|char|enum)\b
        (?:"[^"\n]*"|/\*.*?\*/|//[^\n]*|[^;"])*;)
  | (?P<empty>;)''', re.S | re.X)
_VARIABLE = re.compile(r'''
    (int|double|float|char|enum)\s+(\w+)\s*(?:\[\s*\d*\s*\])?\s*
    (?:\{([^}]*)\})?\s*=\s*(.*?)\s*;$''', re.S | re.X)


def _comment_lines(text):
    if text.startswith('//'):
        lines = [text[2:]]
    else:
        lines = [re.sub(r'^\s*\*(?!/)', '', line)
                 for line in text[2:-2].split('\n')]
    lines = [line.rstrip().lstrip('/') for line in lines]
    # Lines like ********* do not help.
    lines = [line[1:] if line.startswith(' ') else line for line in lines
             if not re.match(r'^[\s*/=-]*$', line)]
    return lines


def parse(text, filename):
    """Returns a list of (kind, value, comment after it on its line)."""
    items = []
    pos = 0
    line = 1
    at_line_start = True
    while pos < len(text):
        match = _TOKEN.match(text, pos)
        if not match:
            raise ConversionError('%s:%d: cannot read "%s"' % (
                filename, line, text[pos:pos + 30].split('\n')[0]))
        kind, token = match.lastgroup, match.group()
        pos = match.end()
        if kind in ('block', 'line'):
            lines = _comment_lines(token)
            if (not at_line_start and len(lines) == 1 and items
                    and items[-1][0] in ('variable', 'section')):
                items[-1][2] = lines[0].strip()
            else:
                items += [['comment', each, None] for each in lines]
        elif kind == 'newline':
            if at_line_start:
                items.append(['blank', None, None])
            at_line_start = True
            line += 1
            continue
        elif kind == 'section':
            items.append(['section', token[1:].strip(), None])
        elif kind == 'statement':
            clean = re.sub(r'"[^"\n]*"|/\*.*?\*/|//[^\n]*',
                           lambda m: m[0] if m[0][0] == '"' else ' ', token,
                           flags=re.S)
            parts = _VARIABLE.match(clean)
            if not parts:
                raise ConversionError('%s:%d: cannot read "%s"' % (
                    filename, line, token))
            names = parts[3] and re.split(r'[\s,]+', parts[3].strip(' \n\t,'))
            items.append(['variable', Variable(parts[1], parts[2], names,
                                               parts[4], line), None])
        if kind != 'space':
            at_line_start = False
        line += token.count('\n')
    return items


def new_filename(name):
    """Returns the name of the new file for an old one."""
    if name.endswith('.l'):
        return name[:-2] + '.cfg.hjson'
    if name.endswith('.p'):
        return name[:-2] + '.hjson'
    return name + '.hjson'


def _format(value):
    text = '%.7g' % value
    return number(text)


class _Section:
    """The variables of a section, or the global ones."""

    def __init__(self, name):
        self.name = name
        self.items = []
        self.lead = []  # comments before it
        self.comment = None

    def variables(self):
        return [item[1] for item in self.items if item[0] == 'variable']

    def value(self, name):
        for variable in reversed(self.variables()):
            if variable.name == name:
                return variable.value.strip('"')
        return None


class PFileConverter:
    def __init__(self, filename, root, warn):
        self.filename = filename
        self.root = root  # directory that names of files are relative to
        self.warn = warn

    def _warn(self, message, line=None):
        where = '%s:%d' % (self.filename, line) if line else self.filename
        self.warn('%s: %s' % (where, message))

    def convert(self, text):
        sections = self._split(parse(text, self.filename))
        self._rename_sections(sections)
        used = set()
        arrays = self._section_arrays(sections, used)
        result = Object()
        include = self._include(sections)
        if include:
            result.set('include', include)
            result.blank()
        for section in sections:
            if section is sections[0]:
                self._convert_section(section, result, arrays.keys())
                continue
            array = next((a for a, members in arrays.items()
                          if section in members), None)
            if array is None:
                self._separate(result, section)
                value = Object()
                self._convert_section(section, value, arrays.keys())
                result.set(section.name, value, section.comment)
            elif section is arrays[array][0]:
                self._separate(result, None)
                elements = []
                for member in arrays[array]:
                    value = Object()
                    for item in member.lead + [['comment', member.comment, None]
                                               ] * bool(member.comment):
                        if item[0] == 'comment':
                            value.comment(item[1])
                    if member.name in used:  # evComponent_0 = "path"
                        value.set('class', re.sub(r'_\d+$', '', member.name))
                    self._convert_section(member, value, arrays.keys())
                    elements.append(value)
                result.set(array, elements)
        return result

    @staticmethod
    def _separate(result, section):
        result.blank()
        for kind, text, _ in section.lead if section else []:
            if kind == 'comment':
                result.comment(text)
            else:
                result.blank()

    def _split(self, items):
        sections = [_Section('')]
        for item in items:
            if item[0] != 'section':
                sections[-1].items.append(item)
                continue
            # Comments right before a section belong to it.
            before = sections[-1].items
            lead = []
            while before and before[-1][0] != 'variable':
                lead.insert(0, before.pop())
            section = _Section(item[1])
            section.comment = item[2]
            section.lead = lead
            if any(s.name == section.name for s in sections):
                raise ConversionError('%s: section %s occurs twice' % (
                    self.filename, section.name))
            sections.append(section)
        return sections

    def _rename_sections(self, sections):
        """Renames sections that have the name of a global variable."""
        names = {variable.name for variable in sections[0].variables()}
        for section in sections[1:]:
            if section.name not in names:
                continue
            old, section.name = section.name, section.name + 'Section'
            self._warn('section %s is now %s, since a variable has the same '
                       'name' % (old, section.name))
            for other in sections:
                for item in other.items:
                    if item[0] == 'variable' and item[1].value == '"%s"' % old:
                        item[1] = item[1]._replace(
                            value='"%s"' % section.name)

    def _section_arrays(self, sections, used):
        """Finds the numbered sections: name of array -> its sections."""
        arrays = collections.OrderedDict()
        numbers = collections.defaultdict(list)
        by_name = {section.name: section for section in sections}
        for section in sections:
            match = re.match(r'([A-Za-z]+)(\d+)$', section.name)
            if match and match[1] in units.SECTION_ARRAYS:
                name = units.SECTION_ARRAYS[match[1]]
                arrays.setdefault(name, []).append(section)
                numbers[name].append(int(match[2]))
        # The oldest format: evComponent_0 = "path", and a section path_0.
        for section in sections:
            for variable in section.variables():
                match = re.match(r'(?:evC|d2kC)omponent_(\d+)$', variable.name)
                if not match:
                    continue
                name = '%s_%s' % (variable.value.strip('"'), match[1])
                if name not in by_name:
                    self._warn('there is no section %s' % name, variable.line)
                    by_name[name] = _Section(name)
                    sections.append(by_name[name])
                arrays.setdefault('components', []).append(by_name[name])
                numbers['components'].append(int(match[1]))
                used.add(name)
        for name, members in arrays.items():
            order = sorted(range(len(members)), key=lambda i: numbers[name][i])
            arrays[name] = [members[i] for i in order]
            if sorted(numbers[name]) != list(range(len(members))):
                self._warn('numbers of the %s are not 0 to %d: %s' % (
                    name, len(members) - 1, sorted(numbers[name])))
        return arrays

    def _include(self, sections):
        for section in sections:
            name = section.value('componentDBFilename')
            if name:
                return [new_filename(self._relative_path(name))]
        return None

    def _relative_path(self, name):
        directory = os.path.dirname(os.path.abspath(self.filename))
        for base in (self.root, directory):
            if os.path.exists(os.path.join(base, name)):
                return os.path.relpath(os.path.join(base, name), directory)
        self._warn('file %s not found' % name)
        return os.path.relpath(os.path.join(self.root, name), directory)

    def _convert_section(self, section, result, arrays):
        section_class = section.value('class') or section.value(
            'componentType') or re.sub(r'(?:_\d+)+$', '', section.name)
        variables = section.variables()
        last = {variable.name: variable for variable in variables}
        done = set()
        pairs = _object_arrays(variables)
        sizes = {name: len(members) for name, members in pairs.items()}
        for kind, item, comment in section.items:
            if kind == 'comment':
                result.comment(item)
                continue
            if kind == 'blank':
                result.blank()
                continue
            name = item.name
            if name in ('M_PI', 'TO_RAD', 'componentDBFilename'):
                continue
            if name in units.DROPPED or re.match(r'(evC|d2kC)omponent_\d+$',
                                                 name):
                continue
            if last[name] is not item:
                if last[name].value != item.value:
                    self._warn('%s is set again in line %d; left out %s' % (
                        name, last[name].line, item.value), item.line)
                continue
            if name in units.COUNTS:
                array = units.COUNTS[name]
                size = sizes.get(array)
                if size is not None and int(item.value) >= size:
                    continue
                if size is not None:
                    self._warn('%s is only %s of %d' % (name, item.value, size),
                               item.line)
                elif name != 'numTaskParams' and array in arrays:
                    continue
            if name in done:
                continue
            pair = _array_member(name)
            if pair:
                array = pair[0]
                members = []
                for index in sorted(pairs[array]):
                    value = Object()
                    for key, variable in pairs[array][index]:
                        done.add(variable.name)
                        new, converted = self._value(
                            last[variable.name], key, section_class)
                        value.set(new, converted)
                    members.append(value)
                result.set(array, members, comment)
                continue
            vector = self._vector(name, last, result, comment, section_class)
            if vector:
                done.update(vector)
                continue
            match = re.match(r'([A-Za-z]+)(\d+)$', name)
            if match and match[1] in units.VALUE_ARRAYS:
                elements = sorted(
                    (int(v[len(match[1]):]), v) for v in last
                    if re.match(match[1] + r'\d+$', v))
                if [i for i, _ in elements] != list(range(len(elements))):
                    self._warn('numbers of %s are not consecutive' % match[1],
                               item.line)
                group = [last[v] for _, v in elements]
                done.update(v.name for v in group)
                key, values = self._values(group, match[1], section_class)
                result.set(
                    key.replace(match[1], units.VALUE_ARRAYS[match[1]], 1),
                    values, comment)
                continue
            key, value = self._value(item, name, section_class)
            result.set(key, value, comment)

    def _vector(self, name, last, result, comment, section_class):
        base, axis = name[:-1], name[-1]
        axes = units.VECTORS.get(base)
        if not axes or axis not in axes:
            return None
        group = [last.get(base + a) for a in axes]
        for i, variable in enumerate(group):
            if variable is None:
                self._warn('%s is missing; using 0' % (base + axes[i]),
                           last[name].line)
                group[i] = Variable('double', base + axes[i], None, '0', 0)
        key, values = self._values(group, base, section_class)
        result.set(key, values, comment)
        return [variable.name for variable in group]

    def _values(self, variables, name, section_class):
        """Converts several variables to an array with a single unit."""
        converted = [self._value(v, name, section_class) for v in variables]
        keys = {key for key, _ in converted}
        if len(keys) > 1:
            raise ConversionError('%s: units of %s differ: %s' % (
                self.filename, name, sorted(keys)))
        return converted[0][0], [value for _, value in converted]

    def _value(self, variable, name, section_class):
        """Returns the new name, and the value."""
        name = units.RENAMED.get(name, name)
        text = variable.value
        if variable.type == 'char':
            text = text.strip('"')
            if re.search(r'\.[pl]$', text):
                text = new_filename(text)
            if name == 'activeMetrics':  # numbers in a string
                return name, [number(each) for each in text.split()]
            return name, text
        if name == 'checkSelfCollisions':
            # The simulator ignored the enum, and checked them for an integer.
            if variable.type == 'enum' and text != 'CD_NONE':
                self._warn('checkSelfCollisions = %s had no effect; '
                           'using false' % text, variable.line)
            return name, variable.type != 'enum'
        if variable.type == 'enum':
            names = units.SECTION_ENUMS.get(
                (section_class, name), units.ENUMS.get(name))
            if names is None:
                raise ConversionError('%s:%d: enum %s is not in the table' % (
                    self.filename, variable.line, name))
            if variable.names != names or text not in names:
                raise ConversionError('%s:%d: %s: expected one of %s' % (
                    self.filename, variable.line, name, ', '.join(names)))
            return name, text
        if name in units.FLAGS:
            if text in ('0', '1'):
                return name, text == '1'
            self._warn('%s should be 0 or 1' % name, variable.line)
        if variable.type == 'int' and name not in units.UNITS:
            return name, number(text)
        unit = units.SECTION_UNITS.get((section_class, name),
                                       units.UNITS.get(name))
        if unit is None:
            raise ConversionError(
                '%s:%d: the unit of %s (section %s) is not in the table' % (
                    self.filename, variable.line, name, section_class))
        return self._quantity(variable, name, unit, text)

    def _quantity(self, variable, name, unit, text):
        if not text.startswith('('):
            return name + ('_' + unit if unit else ''), number(text)
        match = re.match(r'\(\s*([\w.+-]+)\s*([*/+-])\s*([\w.+-]+)\s*\)$', text)
        if not match:
            raise ConversionError('%s:%d: cannot convert %s' % (
                self.filename, variable.line, text))
        a, operator, b = match.groups()
        constants = {'TO_RAD': 1.0, 'M_PI': 180.0}
        is_angle = a in constants or b in constants
        a, b = (constants[x] if x in constants else float(x) for x in (a, b))
        value = {'*': a * b, '/': a / b if b else 0, '+': a + b,
                 '-': a - b}[operator]
        if is_angle:
            if not unit.startswith('rad') or operator in '+-':
                raise ConversionError('%s:%d: %s is an angle, but %s is not' % (
                    self.filename, variable.line, text, name))
            unit = 'deg' + unit[3:]
        return name + ('_' + unit if unit else ''), _format(value)


def _array_member(name):
    """Returns (array, key, index) for a variable like metricMin3."""
    match = re.match(r'([A-Za-z]+)(\d+)$', name)
    if match and match[1] in units.OBJECT_ARRAYS:
        return units.OBJECT_ARRAYS[match[1]] + (int(match[2]),)
    match = re.match(r'(\w+)_(\d+)$', name)
    if match and match[1] in units.PAIR_ARRAYS:
        return units.PAIR_ARRAYS[match[1]] + (int(match[2]),)
    return None


def _object_arrays(variables):
    """Returns array -> index -> [(key, variable)]."""
    arrays = collections.defaultdict(lambda: collections.defaultdict(list))
    seen = set()
    for variable in variables:
        member = _array_member(variable.name)
        if member and variable.name not in seen:
            seen.add(variable.name)
            arrays[member[0]][member[2]].append((member[1], variable))
    return arrays
