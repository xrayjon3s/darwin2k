"""Converts configurations (*.l) and component databases."""

import json
import os
import re

import units
from pfile import ConversionError, _comment_lines
from writer import Object, number

_FLAGS = ('const', 'var', 'commp', 'subp')


def load_modules(filenames):
    modules = {}
    for filename in filenames:
        with open(filename) as f:
            modules.update(json.load(f))
    return modules


def _read_lists(text, filename, warn):
    """Reads nested lists; the elements are strings and lists."""
    root = []
    stack = [root]
    line = 1
    for match in re.finditer(r'\n|[()]|[^\s()]+', text):
        token = match.group()
        if token == '\n':
            line += 1
        elif token == '(':
            stack.append([])
            stack[-2].append(stack[-1])
        elif token == ')':
            if len(stack) == 1:
                warn('%s:%d: ignoring an extra )' % (filename, line))
            else:
                stack.pop()
        else:
            stack[-1].append(token)
    if len(stack) > 1:
        raise ConversionError('%s: %d missing )' % (filename, len(stack) - 1))
    return root


class LFileConverter:
    def __init__(self, filename, modules, database, warn):
        self.filename = filename
        self.modules = modules
        self.database = database
        self.warn = warn

    def _error(self, message):
        return ConversionError('%s: %s' % (self.filename, message))

    def convert(self, text):
        lists = _read_lists(text, self.filename, self.warn)
        # Programs that write configurations put the id after them.
        ids = [each for each in lists if isinstance(each, str)]
        lists = [each for each in lists if not isinstance(each, str)]
        if (not lists or not all(lists) or len(ids) > 1
                or not all(each.isdigit() for each in ids)):
            raise self._error('not a configuration')
        result = Object()
        if isinstance(lists[0][0], str) and lists[0][0] not in _FLAGS:
            # A module database, or a configuration without parentheses.
            result.set('modules', self._modules(lists))
            return result
        configurations = []
        for each in lists:
            if isinstance(each[0], list):
                configurations.append(Object())
                configurations[-1].set('modules', self._modules(each))
            elif each[0] in _FLAGS and configurations:
                params = configurations[-1].get('taskParams')
                if params is None:
                    params = []
                    configurations[-1].set('taskParams', params)
                params.append(self._param(each, 'task parameter'))
            else:
                raise self._error('unexpected (%s' % each[0])
        if len(configurations) == 1:
            if ids:
                configurations[0].set('id', number(ids[0]))
            return configurations[0]
        result.set('configurations', configurations)
        return result

    def _param(self, values, what):
        if (len(values) != 5 or values[0] not in _FLAGS
                or not all(isinstance(v, str) for v in values)):
            raise self._error('%s: bad parameter %s' % (what, values))
        result = Object()
        if values[0] != 'var':
            result.set('flag', values[0])
        for key, value in zip(('min', 'max', 'bits', 'ival'), values[1:]):
            result.set(key, number(value))
        return result

    def _modules(self, lists):
        return [self._module(each, i) for i, each in enumerate(lists)]

    def _module(self, values, index):
        name = values[0]
        what = 'module %d (%s)' % (index, name)
        info = self.modules.get(name)
        if info is None:
            raise self._error('%s: unknown class' % what)
        result = Object()
        result.set('class', name)
        values = values[1:]
        context = None
        if info['context']:
            context = values.pop(0)
            result.set('context', context)
        if len(values) != 2:
            raise self._error('%s: expected parameters and attachments' % what)
        params, attachments = (
            [] if v == 'nil' else v for v in values)
        if len(params) != len(info['params']):
            raise self._error('%s: %d parameters instead of %d' % (
                what, len(params), len(info['params'])))
        new_params = Object()
        chosen = {}  # names of components by parameter
        for i, (key, unit) in enumerate(info['params']):
            value = self._param(params[i], '%s %s' % (what, key))
            if unit == 'component':
                kind, _, ival, _ = value.items[-1]
                depends = info.get('depends', {}).get(str(i), [])
                name = self._component(
                    context, i, ival, [chosen[j] for j in depends], what)
                chosen[i] = self._reference(context, i, name)
                value.items[-1] = (kind, 'component', name, None)
            elif unit:
                key += '_' + unit
            new_params.set(key, value)
        result.set('params', new_params)
        result.set('attachments', [self._attachment(a, what)
                                   for a in attachments])
        return result

    def _component(self, context, param, index, depends, what):
        """Returns the name of a component.

        The index counts only the components that are compatible with those that
        the parameter depends on, for example the gearboxes for a motor.
        """
        if self.database is None:
            return index
        lists = self.database.contexts.get(context)
        if lists is None:
            raise self._error('%s: there is no context %s in %s' % (
                what, context, self.database.filename))
        if param >= len(lists):
            raise self._error('%s: context %s has no list for parameter %d' % (
                what, context, param))
        names = self.database.names(lists[param], depends)
        if not names:
            raise self._error('%s: nothing in list %s is compatible with %s' % (
                what, lists[param], ', '.join(name for _, name in depends)))
        if int(index) >= len(names):
            self.warn('%s: %s: list %s has only %d components%s, not %s; using '
                      'the last' % (
                          self.filename, what, lists[param], len(names),
                          ''.join(' for %s' % name for _, name in depends),
                          index))
        return names[min(int(index), len(names) - 1)][1]

    def _reference(self, context, param, name):
        if self.database is None:
            return None
        list_name = self.database.contexts[context][param]
        return next(each for each in self.database.names(list_name)
                    if each[1] == name)

    def _attachment(self, values, what):
        if len(values) != 3 or values[0] not in _FLAGS:
            raise self._error('%s: bad attachment %s' % (what, values))
        flag, connector, to = values
        result = Object()
        if flag != 'var':
            result.set('flag', flag)
        result.set('connector', number(connector))
        if to != 'nil':
            if len(to) != 4 or to[2] not in ('left', 'right', 'inherit'):
                raise self._error('%s: bad attachment %s' % (what, values))
            other = Object()
            other.set('module', number(to[0]))
            other.set('connector', number(to[1]))
            result.set('to', other)
            result.set('side', to[2])
            result.set('twist_deg', self._param(to[3], what + ' twist'))
        return result


_DB_TOKEN = re.compile(r'''
    (?P<comment>/\*.*?\*/|//[^\n]*) | (?P<newline>\n) | (?P<space>[ \t\r\f]+)
  | "(?P<string>[^"\n]*)" | (?P<word>[A-Za-z_][\w-]*)
  | (?P<number>-?(?:\d+\.?\d*|\.\d+)(?:[eE][+-]?\d+)?) | (?P<sign>[{}=;,])''',
                       re.S | re.X)


class Database:
    """An old component database."""

    def __init__(self, text, filename):
        self.filename = filename
        self.lists = {}  # name -> (comments, [(class, name, comment)])
        self.contexts = {}  # name -> [name of list]
        self.components = {}  # class -> [(name, comments, values, deps)]
        self._tokens = []  # kind, text, line, comments before, comment after
        self._pos = 0
        self._tokenize(text)
        while self._pos < len(self._tokens):
            self._statement()

    def names(self, list_name, depends=()):
        """The (class, name) of everything in a list that is compatible with
        the components in 'depends'."""
        return [(kind, name) for kind, name, _ in self.lists[list_name][1]
                if self._compatible(kind, name, depends)]

    def _compatible(self, kind, name, depends):
        for entry_name, _, _, references in self.components.get(kind, []):
            if entry_name == name and references:
                needed = [reference[:2] for reference in references]
                return all(each in needed for each in depends)
        return True

    def _tokenize(self, text):
        pos, line = 0, 1
        before, section_end = [], False
        while pos < len(text):
            match = _DB_TOKEN.match(text, pos)
            if not match:
                raise ConversionError('%s:%d: cannot read "%s"' % (
                    self.filename, line, text[pos:pos + 20].split('\n')[0]))
            pos = match.end()
            kind = match.lastgroup
            token = match.group(kind)
            if kind == 'comment':
                lines = _comment_lines(token)
                last = self._tokens[-1] if self._tokens else None
                if last and last[2] == line and len(lines) == 1:
                    last[4] = lines[0].strip()
                else:
                    before += lines
                section_end = False
            elif kind == 'newline':
                if section_end:  # a blank line ends a comment
                    before = before and before + [None]
                section_end = True
                line += 1
                continue
            elif kind != 'space':
                self._tokens.append([kind, token, line, before, None])
                before, section_end = [], False
            line += token.count('\n')

    def _peek(self):
        if self._pos >= len(self._tokens):
            raise ConversionError('%s: unexpected end' % self.filename)
        return self._tokens[self._pos]

    def _next(self, *expected):
        token = self._peek()
        if token[0] not in expected and token[1] not in expected:
            raise ConversionError('%s:%d: expected %s, found "%s"' % (
                self.filename, token[2], ' or '.join(expected), token[1]))
        self._pos += 1
        return token

    @staticmethod
    def _comments(*tokens):
        lines = [c for token in tokens for c in token[3]]
        while lines and lines[-1] is None:
            lines.pop()
        # Only what is right above belongs to the entry.
        if None in lines:
            lines = lines[len(lines) - lines[::-1].index(None):]
        return lines

    def _statement(self):
        kind = self._next('word')
        name = self._next('string', 'word')
        opening = self._next('{')
        if kind[1] == 'context':
            lists = {}
            while self._peek()[1] != '}':
                self._next('parameter')
                index = int(self._next('number')[1])
                lists[index] = self._next('string')[1]
                self._next(';')
            self._next('}')
            if sorted(lists) != list(range(len(lists))):
                raise ConversionError('%s: context %s: parameters %s' % (
                    self.filename, name[1], sorted(lists)))
            self._add(self.contexts, name,
                      [lists[i] for i in range(len(lists))])
        elif kind[1] == 'componentList':
            comments = self._comments(kind) + [opening[4]] * bool(opening[4])
            self._add(self.lists, name, (comments, self._references()))
        else:
            if kind[1] not in units.PROPERTIES:
                raise ConversionError('%s:%d: unknown class %s' % (
                    self.filename, kind[2], kind[1]))
            comments = self._comments(kind) + [opening[4]] * bool(opening[4])
            values = self._values(kind[1], comments)
            self._next('{')
            entries = self.components.setdefault(kind[1], [])
            if any(entry[0] == name[1] for entry in entries):
                raise ConversionError('%s:%d: %s "%s" exists twice' % (
                    self.filename, name[2], kind[1], name[1]))
            entries.append((name[1], comments, values, self._references()))

    def _add(self, table, name, value):
        if name[1] in table:
            raise ConversionError('%s:%d: "%s" exists twice' % (
                self.filename, name[2], name[1]))
        table[name[1]] = value

    def _references(self):
        result = []
        while self._peek()[1] != '}':
            kind = self._next('word')
            name = self._next('string')
            end = self._next(';')
            result.append((kind[1], name[1], name[4] or end[4]))
        self._next('}')
        return result

    def _values(self, kind, comments):
        result = Object()
        while self._peek()[1] != '}':
            key = self._next('word')
            comments += self._comments(key)
            self._next('=')
            value = self._next('number', 'string')
            # Some files lack the last semicolon.
            end = value if self._peek()[1] == '}' else self._next(';')
            new = units.PROPERTIES[kind].get(key[1])
            if new is None:
                raise ConversionError('%s:%d: unknown property %s of %s' % (
                    self.filename, key[2], key[1], kind))
            result.set(new, number(value[1]) if value[0] == 'number'
                       else value[1])
            if end[4]:
                comments.append(end[4])
        comments += self._comments(self._next('}'))
        return result

    @staticmethod
    def _grouped(references):
        result = Object()
        groups = {}
        for kind, name, comment in references:
            if kind not in groups:
                groups[kind] = []
                result.set(kind, groups[kind])
            groups[kind].append(name)
        return result

    def convert(self):
        database = Object()
        components = Object()
        for kind, entries in self.components.items():
            group = Object()
            for name, comments, values, references in entries:
                for comment in comments:
                    group.comment(comment)
                if references:
                    values.set('dependencies', self._grouped(references))
                group.set(name, values)
            components.set(kind, group)
        database.set('components', components)
        lists = Object()
        for name, (comments, references) in self.lists.items():
            for comment in comments:
                lists.comment(comment)
            lists.set(name, self._grouped(references))
        database.set('lists', lists)
        contexts = Object()
        for name, names in self.contexts.items():
            for each in names:
                if each not in self.lists:
                    raise ConversionError('%s: context %s: no list %s' % (
                        self.filename, name, each))
            contexts.set(name, names)
        database.set('contexts', contexts)
        root = Object()
        root.set('componentDB', database)
        return root


def convert_database(text, filename):
    return Database(text, os.path.relpath(filename)).convert()
