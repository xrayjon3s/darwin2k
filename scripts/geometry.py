#!/usr/bin/env python3
"""Writes polyhedra and terrain in the formats that Darwin2K reads.

usage: geometry.py [options] <shape> [...]; geometry.py <shape> -h shows more.

The result goes to the standard output. --as sets its format:
  obstacle   a file with one obstacle, for obstacleFilename and terrainFilename
  mpolys     a file with one polyhedron, for payloads
  mpoly      only the polyhedron, to put it into a file with others
"""

import argparse
import math
import random
import sys


class Error(Exception):
    pass


# Shapes are lists of points, and of faces with the indices of their points,
# counterclockwise if seen from outside.


def circle(radius, count=12):
    angles = [2 * math.pi * i / count for i in range(count)]
    return [(radius * math.cos(a), radius * math.sin(a)) for a in angles]


def cylinder(radius, height, center):
    x0, y0, z0 = center
    points = []
    for x, y in circle(radius):
        points += [(x + x0, y + y0, z0 + height), (x + x0, y + y0, z0)]
    n = len(points) // 2
    faces = [[2 * i for i in range(n)], [2 * i + 1 for i in reversed(range(n))]]
    for i in range(n):
        j = (i + 1) % n
        faces.append([2 * i, 2 * i + 1, 2 * j + 1, 2 * j])
    return points, faces


def box(size, center):
    low = [c - s / 2 for c, s in zip(center, size)]
    high = [c + s / 2 for c, s in zip(center, size)]
    points = [(x, y, z) for z in (low[2], high[2])
              for x, y in ((low[0], low[1]), (high[0], low[1]),
                           (high[0], high[1]), (low[0], high[1]))]
    return points, [[3, 2, 1, 0], [4, 5, 6, 7], [0, 1, 5, 4], [2, 3, 7, 6],
                    [1, 2, 6, 5], [0, 4, 7, 3]]


def wheel(radius, center):
    """A disk in the x-z plane that faces y."""
    points = [(x + center[0], 0, z + center[1]) for x, z in circle(radius)]
    return points, [list(reversed(range(len(points))))]


def terrain(nx, ny, cell, origin, angle_deg, heights):
    """Two triangles for each cell. heights has a row of nx values for each y."""
    if nx < 2 or ny < 2:
        raise Error('a map needs at least 2 x 2 points')
    if len(heights) != nx * ny:
        raise Error('%d points expected, but there are %d' %
                    (nx * ny, len(heights)))
    c, s = math.cos(math.radians(angle_deg)), math.sin(math.radians(angle_deg))
    points = []
    for i, z in enumerate(heights):
        x, y = cell[0] * (i % nx), cell[1] * (i // nx)
        points.append((origin[0] + c * x - s * y, origin[1] + s * x + c * y, z))
    faces = []
    for j in range(ny - 1):
        for i in range(nx - 1):
            a = j * nx + i
            faces += [[a, a + 1, a + nx], [a + 1, a + nx + 1, a + nx]]
    return points, faces


def format_mpoly(points, faces, color, density):
    lines = ['%g' % density, '%g %g %g' % tuple(color), str(len(points)), '']
    lines += ['%.9g %.9g %.9g' % tuple(point) for point in points]
    lines += ['', str(len(faces)), '']
    for face in faces:
        lines += [str(len(face)), ' '.join(map(str, face))]
    return '\n'.join(lines) + '\n'


def read_map(name):
    """Reads a map: numbers of points, cell size, origin, angle, friction,
    color, and then the heights. # starts a comment."""
    with open(name, encoding='utf-8') as file:
        values = [float(x) for line in file
                  for x in line.split('#')[0].split()]
    if len(values) < 12:
        raise Error('%s is too short' % name)
    return {'nx': int(values[0]), 'ny': int(values[1]), 'cell': values[2:4],
            'origin': values[4:6], 'angle_deg': values[6],
            'heights': values[12:]}, values[7:9], values[9:12]


def subsample(text, step):
    """Keeps every step-th point of the elevation maps in an obstacle file."""
    if step < 1:
        raise Error('the step has to be positive')
    tokens = iter(text.split())

    def take(count):
        return [next(tokens) for _ in range(count)]

    out = []
    try:
        count = int(next(tokens))
        out.append(str(count))
        for _ in range(count):
            kind = next(tokens)
            out += [kind, ' '.join(take(2))]  # friction
            if kind == 'elevationMap':
                nx, ny = map(int, take(2))
                cell = [float(x) * step for x in take(2)]
                origin = take(2)
                rows = [take(nx) for _ in range(ny)][::step]
                rows = [row[::step] for row in rows]
                out += ['%d %d' % (len(rows[0]), len(rows)),
                        '%g %g' % tuple(cell), ' '.join(origin)]
                out += [' '.join(row) for row in rows]
            elif kind == 'polyhedron':
                out += [' '.join(take(1)), ' '.join(take(3))]
                points = int(next(tokens))
                out.append(str(points))
                out += [' '.join(take(3)) for _ in range(points)]
                faces = int(next(tokens))
                out.append(str(faces))
                for _ in range(faces):
                    corners = int(next(tokens))
                    out += [str(corners), ' '.join(take(corners))]
            else:
                raise Error('unknown type of obstacle: %s' % kind)
    except StopIteration:
        raise Error('the file ends too early') from None
    return '\n'.join(out) + '\n'


def parse_arguments(argv):
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--as', dest='format', default='obstacle',
                        choices=['obstacle', 'mpolys', 'mpoly'])
    parser.add_argument('--friction', type=float, nargs=2,
                        metavar=('STATIC', 'DYNAMIC'), help='default 0.8 0.6')
    parser.add_argument('--color', type=float, nargs=3,
                        metavar=('R', 'G', 'B'), help='default 0.7 0.5 0.2')
    parser.add_argument('--density', type=float, default=1, help='kg/m^3')
    shapes = parser.add_subparsers(dest='shape', metavar='shape')
    shapes.required = True

    def add(name, text, *numbers):
        shape = shapes.add_parser(name, help=text, description=text)
        for number in numbers:
            shape.add_argument(number, type=float)
        return shape

    def add_center(shape, names):
        shape.add_argument('--center', type=float, nargs=len(names),
                           default=[0] * len(names), metavar=tuple(names))

    add_center(add('cylinder', 'cylinder around an axis parallel to z; its '
                   'center is that of the bottom', 'radius', 'height'), 'XYZ')
    add_center(add('box', 'box', 'x', 'y', 'z'), 'XYZ')
    add_center(add('wheel', 'disk in the x-z plane', 'radius'), 'XZ')
    c = add('map', 'terrain from an elevation map like sampleElMap.dat')
    c.add_argument('file')
    c = add('random-map', 'random terrain')
    c.add_argument('points', type=int, nargs=2, help='in x and y')
    c.add_argument('--cell', type=float, nargs=2, default=[1, 1],
                   metavar=('X', 'Y'))
    c.add_argument('--origin', type=float, nargs=2, default=[0, 0],
                   metavar=('X', 'Y'))
    c.add_argument('--angle', type=float, default=0, help='in degrees')
    c.add_argument('--max', type=float, default=1, help='largest height')
    c.add_argument('--count', type=int, default=1,
                   help='average this many random numbers for each point')
    c.add_argument('--exponent', type=float, default=1,
                   help='of the averages; more than 1 makes it flatter')
    c.add_argument('--seed', type=int, help='for the same map again')
    c = add('subsample', 'an obstacle file with coarser elevation maps')
    c.add_argument('file')
    c.add_argument('step', type=int, help='keep every step-th point')
    return parser.parse_args(argv)


def make(args):
    friction, color = [0.8, 0.6], [0.7, 0.5, 0.2]
    if args.shape == 'subsample':
        with open(args.file, encoding='utf-8') as file:
            return subsample(file.read(), args.step)
    if args.shape == 'cylinder':
        shape = cylinder(args.radius, args.height, args.center)
    elif args.shape == 'box':
        shape = box([args.x, args.y, args.z], args.center)
    elif args.shape == 'wheel':
        shape = wheel(args.radius, args.center)
    elif args.shape == 'map':
        elevation_map, friction, color = read_map(args.file)
        shape = terrain(**elevation_map)
    else:
        generator = random.Random(args.seed)
        nx, ny = args.points
        heights = [args.max * (sum(generator.random() for _ in
                                   range(args.count)) / args.count)
                   ** args.exponent for _ in range(nx * ny)]
        shape = terrain(nx, ny, args.cell, args.origin, args.angle, heights)
    header = {'obstacle': '1\npolyhedron\n%g %g\n' %
                          tuple(args.friction or friction),
              'mpolys': '1\n', 'mpoly': ''}[args.format]
    return header + format_mpoly(*shape, args.color or color, args.density)


def main(argv):
    try:
        sys.stdout.write(make(parse_arguments(argv)))
    except (Error, OSError, ValueError) as error:
        sys.exit('geometry.py: %s' % error)


if __name__ == '__main__':
    main(sys.argv[1:])
