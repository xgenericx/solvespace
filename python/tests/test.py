from unittest import TestCase, skipUnless
import slvs
# from solvespace import ConstraintType, E_NONE
from math import radians, sqrt
from os import environ

class CoreTest(TestCase):
  def test_crank_rocker(self):
    """Crank rocker example."""
    print("Crank rocker")
    slvs.clear_sketch()
    g = 1
    wp = slvs.add_base_2d(g)
    p0 = slvs.add_point_2d(g, 0, 0, wp)
    slvs.dragged(g, p0, wp)
    p1 = slvs.add_point_2d(g, 90, 0, wp)
    slvs.dragged(g, p1, wp)
    line0 = slvs.add_line_2d(g, p0, p1, wp)
    p2 = slvs.add_point_2d(g, 20, 20, wp)
    p3 = slvs.add_point_2d(g, 0, 10, wp)
    p4 = slvs.add_point_2d(g, 30, 20, wp)
    slvs.distance(g, p2, p3, 40, wp)
    slvs.distance(g, p2, p4, 40, wp)
    slvs.distance(g, p3, p4, 70, wp)
    slvs.distance(g, p0, p3, 35, wp)
    slvs.distance(g, p1, p4, 70, wp)
    line1 = slvs.add_line_2d(g, p0, p3, wp)
    slvs.angle(g, line0, line1, 45, wp, False)
    # slvs.add_constraint(g, ConstraintType.ANGLE, wp, 45.0, E_NONE, E_NONE, line0, line1)

    result = slvs.solve_sketch(g, False)
    self.assertEqual(result['result'], slvs.ResultFlag.OKAY)
    x = slvs.get_param_value(p2['param'][0])
    y = slvs.get_param_value(p2['param'][1])
    self.assertAlmostEqual(39.54852, x, 4)
    self.assertAlmostEqual(61.91009, y, 4)

  def test_involute(self):
    """Involute example."""
    print("Involute")
    r = 10
    angle = 45
    slvs.clear_sketch()
    g = 1
    wp = slvs.add_base_2d(g)
    p0 = slvs.add_point_2d(g, 0, 0, wp)
    slvs.dragged(g, p0, wp)
    p1 = slvs.add_point_2d(g, 0, 10, wp)
    slvs.distance(g, p0, p1, r, wp)
    line0 = slvs.add_line_2d(g, p0, p1, wp)

    p2 = slvs.add_point_2d(g, 10, 10, wp)
    line1 = slvs.add_line_2d(g, p1, p2, wp)
    slvs.distance(g, p1, p2, r * radians(angle), wp)
    slvs.perpendicular(g, line0, line1, wp, False)

    p3 = slvs.add_point_2d(g, 10, 0, wp)
    slvs.dragged(g, p3, wp)
    line_base = slvs.add_line_2d(g, p0, p3, wp)
    slvs.angle(g, line0, line_base, angle, wp, False)

    result = slvs.solve_sketch(g, False)
    print("result", result)
    self.assertEqual(result['result'], slvs.ResultFlag.OKAY)
    x = slvs.get_param_value(p2['param'][0])
    y = slvs.get_param_value(p2['param'][1])
    self.assertAlmostEqual(12.62467, x, 4)
    self.assertAlmostEqual(1.51746, y, 4)

  def test_jansen_linkage(self):
    """Jansen's linkage example."""

    print("Jansen's linkage")
    slvs.clear_sketch()
    g = 1
    wp = slvs.add_base_2d(g)
    p0 = slvs.add_point_2d(g, 0, 0, wp)
    slvs.dragged(g, p0, wp)

    p1 = slvs.add_point_2d(g, 0, 20, wp)
    slvs.distance(g, p0, p1, 15, wp)
    line0 = slvs.add_line_2d(g, p0, p1, wp)

    p2 = slvs.add_point_2d(g, -38, -7.8, wp)
    slvs.dragged(g, p2, wp)
    p3 = slvs.add_point_2d(g, -50, 30, wp)
    p4 = slvs.add_point_2d(g, -70, -15, wp)
    slvs.distance(g, p2, p3, 41.5, wp)
    slvs.distance(g, p3, p4, 55.8, wp)
    slvs.distance(g, p2, p4, 40.1, wp)

    p5 = slvs.add_point_2d(g, -50, -50, wp)
    p6 = slvs.add_point_2d(g, -10, -90, wp)
    p7 = slvs.add_point_2d(g, -20, -40, wp)
    slvs.distance(g, p5, p6, 65.7, wp)
    slvs.distance(g, p6, p7, 49.0, wp)
    slvs.distance(g, p5, p7, 36.7, wp)

    slvs.distance(g, p1, p3, 50, wp)
    slvs.distance(g, p1, p7, 61.9, wp)

    p8 = slvs.add_point_2d(g, 20, 0, wp)
    line_base = slvs.add_line_2d(g, p0, p8, wp)
    slvs.angle(g, line0, line_base, 45, wp, False)

    result = slvs.solve_sketch(g, False)
    print("result", result)
    self.assertEqual(result['result'], slvs.ResultFlag.OKAY)
    x = slvs.get_param_value(p8['param'][0])
    y = slvs.get_param_value(p8['param'][1])
    self.assertAlmostEqual(18.93036, x, 4)
    self.assertAlmostEqual(13.63778, y, 4)

  def test_nut_cracker(self):
    print("Nut cracker")

    h0 = 0.5
    b0 = 0.75
    r0 = 0.25
    n1 = 1.5
    n2 = 2.3
    l0 = 3.25

    slvs.clear_sketch()
    g = 1
    wp = slvs.add_base_2d(g)
    p0 = slvs.add_point_2d(g, 0, 0, wp)
    slvs.dragged(g, p0, wp)

    p1 = slvs.add_point_2d(g, 2, 2, wp)
    p2 = slvs.add_point_2d(g, 2, 0, wp)
    line0 = slvs.add_line_2d(g, p0, p2, wp)
    slvs.horizontal(g, line0, wp)
    line1 = slvs.add_line_2d(g, p1, p2, wp)
    p3 = slvs.add_point_2d(g, b0 / 2, h0, wp)
    slvs.dragged(g, p3, wp)
    slvs.distance(g, p3, line1, r0, wp)
    slvs.distance(g, p0, p1, n1, wp)
    slvs.distance(g, p1, p2, n2, wp)

    result = slvs.solve_sketch(g, False)
    print("result", result)
    self.assertEqual(result['result'], slvs.ResultFlag.OKAY)
    x = slvs.get_param_value(p2['param'][0])
    print("x", x)
    ans_min = x - b0 / 2
    ans_max = l0 - r0 - b0 / 2
    self.assertAlmostEqual(1.01576, ans_min, 4)
    self.assertAlmostEqual(2.625, ans_max, 4)

  def test_pydemo(self):
    """Some sample code for slvs.dll.
    We draw some geometric entities, provide initial guesses for their positions,
    and then constrain them. The solver calculates their new positions,
    in order to satisfy the constraints.

    Copyright 2008-2013 Jonathan Westhues.
    Copyright 2016-2017 Yuan Chang [pyslvs@gmail.com] Solvespace bundled.

    An example of a constraint in 2d. In our first group, we create a workplane
    along the reference frame's xy plane. In a second group, we create some
    entities in that group and dimension them.
    """

    slvs.clear_sketch()
    g1 = 1
    g2 = 2
    # First, we create our workplane. Its origin corresponds to the origin
    # of our base frame (x y z) = (0 0 0)
    p101 = slvs.add_point_3d(g1, 0, 0, 0)
    # and it is parallel to the xy plane, so it has basis vectors (1 0 0)
    # and (0 1 0).
    (w, vx, vy, vz) = slvs.make_quaternion(1, 0, 0, 0, 1, 0)
    n102 = slvs.add_normal_3d(g1, w, vx, vy, vz)
    wp200 = slvs.add_workplane(g1, p101, n102)

    # Now create a second group. We'll solve group 2, while leaving group 1
    # constant; so the workplane that we've created will be locked down,
    # and the solver can't move it.
    p301 = slvs.add_point_2d(g2, 10, 20, wp200)
    p302 = slvs.add_point_2d(g2, 20, 10, wp200)

    # And we create a line segment with those endpoints.
    l400 = slvs.add_line_2d(g2, p301, p302, wp200)

    # Now three more points.
    p303 = slvs.add_point_2d(g2, 100, 120, wp200)
    p304 = slvs.add_point_2d(g2, 120, 110, wp200)
    p305 = slvs.add_point_2d(g2, 115, 115, wp200)

    # And arc, centered at point 303, starting at point 304, ending at
    # point 305.
    a401 = slvs.add_arc(g2, n102, p303, p304, p305, wp200)

    # Now one more point, and a distance
    p306 = slvs.add_point_2d(g2, 200, 200, wp200)
    d307 = slvs.add_distance(g2, 30, wp200)

    # And a complete circle, centered at point 306 with radius equal to
    # distance 307. The normal is 102, the same as our workplane.
    c402 = slvs.add_circle(g2, n102, p306, d307, wp200)

    # The length of our line segment is 30.0 units.
    slvs.distance(g2, p301, p302, 30, wp200)

    # And the distance from our line segment to the origin is 10.0 units.
    slvs.distance(g2, p101, l400, 10, wp200)

    # And the line segment is vertical.
    slvs.vertical(g2, l400, wp200)

    # And the distance from one endpoint to the origin is 15.0 units.
    slvs.distance(g2, p301, p101, 15, wp200)

    # The arc and the circle have equal radius.
    slvs.equal(g2, a401, c402, wp200)

    # The arc has radius 17.0 units.
    slvs.diameter(g2, a401, 17 * 2)

    # If the solver fails, then aslvs it to report which constraints caused
    # the problem.

    # And solve.
    g1result = slvs.solve_sketch(g1, False)
    g2result = slvs.solve_sketch(g2, False)
    self.assertEqual(g2result['result'], slvs.ResultFlag.OKAY)
    x = slvs.get_param_value(p301['param'][0])
    y = slvs.get_param_value(p301['param'][1])
    self.assertAlmostEqual(10, x, 4)
    self.assertAlmostEqual(11.18030, y, 4)
    x = slvs.get_param_value(p302['param'][0])
    y = slvs.get_param_value(p302['param'][1])
    self.assertAlmostEqual(10, x, 4)
    self.assertAlmostEqual(-18.81966, y, 4)
    x = slvs.get_param_value(p303['param'][0])
    y = slvs.get_param_value(p303['param'][1])
    self.assertAlmostEqual(101.11418, x, 4)
    self.assertAlmostEqual(119.04153, y, 4)
    x = slvs.get_param_value(p304['param'][0])
    y = slvs.get_param_value(p304['param'][1])
    self.assertAlmostEqual(116.47661, x, 4)
    self.assertAlmostEqual(111.76171, y, 4)
    x = slvs.get_param_value(p305['param'][0])
    y = slvs.get_param_value(p305['param'][1])
    self.assertAlmostEqual(117.40922, x, 4)
    self.assertAlmostEqual(114.19676, y, 4)
    x = slvs.get_param_value(p306['param'][0])
    y = slvs.get_param_value(p306['param'][1])
    self.assertAlmostEqual(200, x, 4)
    self.assertAlmostEqual(200, y, 4)
    x = slvs.get_param_value(d307['param'][0])
    self.assertAlmostEqual(17, x, 4)
    self.assertEqual(6, g2result['dof'])


# The constraints anywhere along a cubic, which solve for where along it, as
# parameters of their own, checked against the cubic Bezier formula. These
# match those of test/slvs/test.c, which run against the library itself.

# Near enough, for a solve that's converged.
TOLERANCE = 1e-6

# A workplane: its origin, and its basis vectors.
XY = ((0, 0, 0), (1, 0, 0), (0, 1, 0))
TILTED = ((1, 2, 3), (0.6, 0.8, 0), (-0.48, 0.36, 0.8))

# The cubic of most of the tests, in a workplane: an arch from (0, 0) to
# (10, 0), 3.75 high at its middle. Along it, x is 9t + 3t^2 - 2t^3, which
# goes on rising past its end until t is 1.82, and back before its start to
# -0.82; and y is 15t(1 - t). And another, above it and upside down, but not
# quite touching it.
ARCH = ((0, 0), (3, 5), (7, 5), (10, 0))
OVER_ARCH = ((1, 7), (4, 3.3), (6, 3.3), (9, 7))

def plus(a, b):
  return tuple(x + y for x, y in zip(a, b))

def minus(a, b):
  return tuple(x - y for x, y in zip(a, b))

def scaled(a, s):
  return tuple(x*s for x in a)

def dot(a, b):
  return sum(x*y for x, y in zip(a, b))

def cross(a, b):
  return (a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0])

def distance(a, b):
  return sqrt(dot(minus(a, b), minus(a, b)))

def sin_between(a, b):
  return sqrt(dot(cross(a, b), cross(a, b))/(dot(a, a)*dot(b, b)))

def cos_between(a, b):
  return abs(dot(a, b))/sqrt(dot(a, a)*dot(b, b))

def in_plane(pl, u, v):
  return plus(pl[0], plus(scaled(pl[1], u), scaled(pl[2], v)))

def normal_of(pl):
  return cross(pl[1], pl[2])

def control_points(pl, uv=ARCH):
  return [in_plane(pl, u, v) for u, v in uv]

def bezier_at(q, t):
  """The cubic Bezier with these control points at t, from 0 at its start to
  1 at its end, and past either end the same polynomial carried on."""
  s = 1 - t
  return plus(plus(scaled(q[0], s*s*s), scaled(q[1], 3*s*s*t)),
              plus(scaled(q[2], 3*s*t*t), scaled(q[3], t*t*t)))

def bezier_tangent(q, t):
  s = 1 - t
  return plus(plus(scaled(minus(q[1], q[0]), 3*s*s), scaled(minus(q[2], q[1]), 6*s*t)),
              scaled(minus(q[3], q[2]), 3*t*t))

def least(f, lo, hi, samples=2000):
  """Where f is least from lo to hi: the least of so many samples, then
  between the samples either side of that, by golden section."""
  step = (hi - lo)/samples
  best = min((lo + step*i for i in range(samples + 1)), key=f)
  a, b = max(lo, best - step), min(hi, best + step)
  g = (sqrt(5) - 1)/2
  c, d = b - g*(b - a), a + g*(b - a)
  fc, fd = f(c), f(d)
  for _ in range(200):
    if b - a <= 1e-15:
      break
    if fc < fd:
      b, d, fd = d, c, fc
      c = b - g*(b - a)
      fc = f(c)
    else:
      a, c, fc = c, d, fd
      d = a + g*(b - a)
      fd = f(d)
  return (a + b)/2

def nearest_t(q, p, lo=0, hi=1, samples=2000):
  return least(lambda t: distance(bezier_at(q, t), p), lo, hi, samples)

def t_at_x(q, x, lo, hi):
  """Where along the cubic its x is as given, where x rises from lo to hi."""
  for _ in range(200):
    mid = (lo + hi)/2
    if bezier_at(q, mid)[0] < x:
      lo = mid
    else:
      hi = mid
  return (lo + hi)/2

def to_line(q, a, b, t):
  d = minus(b, a)
  c = cross(minus(bezier_at(q, t), a), d)
  return sqrt(dot(c, c)/dot(d, d))

def point_at(p, pl=XY):
  """Where a point is now, in 3d: a point in a workplane, where it puts it."""
  if p['wrkpl'] == 0:
    return tuple(slvs.get_param_value(h) for h in p['param'][:3])
  return in_plane(pl, slvs.get_param_value(p['param'][0]), slvs.get_param_value(p['param'][1]))

def workplane(g, pl):
  """A workplane in group g, and its normal, for circles and arcs in it."""
  nm = slvs.add_normal_3d(g, *slvs.make_quaternion(*pl[1], *pl[2]))
  return slvs.add_workplane(g, slvs.add_point_3d(g, *pl[0]), nm), nm

def cubic_in(g, wp, uv):
  pts = [slvs.add_point_2d(g, u, v, wp) for u, v in uv]
  return slvs.add_cubic(g, *pts, wp), pts

class CubicCase(TestCase):
  def setUp(self):
    slvs.clear_sketch()

  def assertNear(self, a, b):
    self.assertAlmostEqual(a, b, delta=TOLERANCE)

  def assertSolved(self, dof=None):
    result = slvs.solve_sketch(2, False)
    self.assertEqual(result['result'], slvs.ResultFlag.OKAY)
    if dof is not None:
      self.assertEqual(result['dof'], dof)
    return result

  def assertOnCubic(self, q, p, lo=0, hi=1):
    self.assertNear(distance(p, bezier_at(q, nearest_t(q, p, lo, hi))), 0)

  def assertLineTangent(self, q, a, b):
    """Where the cubic goes along the line, near where it's nearest it, it
    touches it; found by the angle, which crosses zero there."""
    near = least(lambda t: to_line(q, a, b, t), 0, 1)
    along = lambda t: sin_between(bezier_tangent(q, t), minus(b, a))
    t = least(along, near - 0.05, near + 0.05)
    self.assertNear(to_line(q, a, b, t), 0)
    self.assertNear(along(t), 0)

  def assertLineNormal(self, q, a, b):
    t = least(lambda t: to_line(q, a, b, t), 0, 1)
    self.assertNear(to_line(q, a, b, t), 0)
    self.assertNear(cos_between(bezier_tangent(q, t), minus(b, a)), 0)

  def assertCircleTangent(self, q, center, radius):
    t = nearest_t(q, center)
    self.assertNear(distance(bezier_at(q, t), center), radius)
    self.assertNear(cos_between(bezier_tangent(q, t), minus(bezier_at(q, t), center)), 0)

  def assertCubicsTangent(self, qa, qb):
    def nearest_on_b(ta):
      return nearest_t(qb, bezier_at(qa, ta), samples=200)
    near = least(lambda ta: distance(bezier_at(qa, ta), bezier_at(qb, nearest_on_b(ta))), 0, 1, 400)
    along = lambda ta: sin_between(bezier_tangent(qa, ta), bezier_tangent(qb, nearest_on_b(ta)))
    ta = least(along, near - 0.05, near + 0.05, 400)
    tb = nearest_t(qb, bezier_at(qa, ta))
    self.assertNear(distance(bezier_at(qa, ta), bezier_at(qb, tb)), 0)
    self.assertNear(sin_between(bezier_tangent(qa, ta), bezier_tangent(qb, tb)), 0)

class CubicTest(CubicCase):
  """A point on a cubic anywhere along it."""

  def test_pt_on_cubic_workplane(self):
    """The point goes to where the cubic is nearest it, since the solver
    starts from there, and need move it no farther."""
    wp = slvs.add_base_2d(1)
    cubic, _ = cubic_in(1, wp, ARCH)
    p = slvs.add_point_2d(2, 4, 5, wp)
    c = slvs.coincident(2, p, cubic, wp)
    self.assertEqual(c['type'], slvs.ConstraintType.PT_ON_CUBIC)
    self.assertEqual(c['entityA'], cubic['h'])
    self.assertSolved(dof=1)
    q = control_points(XY)
    self.assertNear(distance(point_at(p), bezier_at(q, nearest_t(q, (4, 5, 0)))), 0)

  def test_pt_on_cubic_repeated(self):
    """Solved again and again, as where the point must be is moved: along the
    cubic, then past its end, then back along it."""
    wp = slvs.add_base_2d(1)
    cubic, _ = cubic_in(1, wp, ARCH)
    p = slvs.add_point_2d(2, 4, 5, wp)
    slvs.coincident(2, p, cubic, wp)
    self.assertSolved(dof=1)
    at = slvs.add_point_2d(1, 8, 0, wp)
    slvs.vertical(2, p, wp, at)
    q = control_points(XY)
    for x in (8, 12, 5, 9.5):
      slvs.set_param_value(at['param'][0], x)
      self.assertSolved(dof=0)
      t = t_at_x(q, x, -0.8, 1.8)
      self.assertNear(point_at(p)[0], x)
      self.assertNear(point_at(p)[1], 15*t*(1 - t))

  def test_pt_on_cubic_before_start(self):
    wp = slvs.add_base_2d(1)
    cubic, _ = cubic_in(1, wp, ARCH)
    at = slvs.add_point_2d(1, -2, 0, wp)
    p = slvs.add_point_2d(2, -1, -3, wp)
    slvs.coincident(2, p, cubic, wp)
    slvs.vertical(2, p, wp, at)
    self.assertSolved(dof=0)
    t = t_at_x(control_points(XY), -2, -0.8, 0)
    self.assertLess(t, 0)
    self.assertNear(point_at(p)[0], -2)
    self.assertNear(point_at(p)[1], 15*t*(1 - t))

  def test_pt_on_cubic_3d(self):
    """A point free in 3d, on a cubic in a workplane that's tilted, and away
    from the origin."""
    wp, _ = workplane(1, TILTED)
    cubic, _ = cubic_in(1, wp, ARCH)
    start = plus(in_plane(TILTED, 4, 5), scaled(normal_of(TILTED), 2))
    p = slvs.add_point_3d(2, *start)
    c = slvs.coincident(2, p, cubic, slvs.E_FREE_IN_3D)
    self.assertEqual(c['type'], slvs.ConstraintType.PT_ON_CUBIC)
    self.assertSolved(dof=1)
    q = control_points(TILTED)
    self.assertNear(distance(point_at(p), bezier_at(q, nearest_t(q, start))), 0)

  def test_pt_on_line_repeated(self):
    """Where along the line must be free to change on a second solve too."""
    wp = slvs.add_base_2d(1)
    line = slvs.add_line_2d(1, slvs.add_point_2d(1, 0, 0, wp), slvs.add_point_2d(1, 10, 0, wp), wp)
    p = slvs.add_point_2d(2, 3, 1, wp)
    self.assertEqual(slvs.coincident(2, p, line, wp)['type'], slvs.ConstraintType.PT_ON_LINE)
    self.assertSolved()
    slvs.vertical(2, p, wp, slvs.add_point_2d(1, 7, 5, wp))
    self.assertSolved(dof=0)
    self.assertNear(point_at(p)[0], 7)
    self.assertNear(point_at(p)[1], 0)

  def test_add_after_solve(self):
    """The new points' parameters don't take the handles of those of
    constraints still to be generated."""
    wp = slvs.add_base_2d(1)
    cubic, _ = cubic_in(1, wp, ARCH)
    a = slvs.add_point_2d(2, 4, 5, wp)
    slvs.coincident(2, a, cubic, wp)
    self.assertSolved()
    more = [slvs.add_point_2d(2, 2 + 2*i, 4, wp) for i in range(4)]
    slvs.coincident(2, more[0], cubic, wp)
    self.assertSolved(dof=8)
    q = control_points(XY)
    self.assertOnCubic(q, point_at(a))
    self.assertOnCubic(q, point_at(more[0]))

  def test_helpers_pick_types(self):
    """Each helper makes the constraint it should: anywhere along a cubic, or
    at an end of one, where they share it."""
    wp, nm = workplane(1, XY)
    cubic, pt = cubic_in(1, wp, ARCH)
    at_end = slvs.add_line_2d(2, pt[3], slvs.add_point_2d(2, 14, -2, wp), wp)
    apart = slvs.add_line_2d(2, slvs.add_point_2d(2, 2, 6, wp), slvs.add_point_2d(2, 8, 6, wp), wp)
    circle = slvs.add_circle(2, nm, slvs.add_point_2d(2, 5, 7, wp), slvs.add_distance(2, 2.5, wp), wp)
    arc = slvs.add_arc(2, nm, slvs.add_point_2d(2, 5, 7, wp), slvs.add_point_2d(2, 2.5, 7, wp),
                       slvs.add_point_2d(2, 7.5, 7, wp), wp)
    other, _ = cubic_in(2, wp, OVER_ARCH)
    T = slvs.ConstraintType
    self.assertEqual(slvs.tangent(2, cubic, at_end, slvs.E_FREE_IN_3D)['type'], T.CUBIC_LINE_TANGENT)
    c = slvs.tangent(2, apart, cubic, wp)
    self.assertEqual(c['type'], T.CUBIC_LINE_TANGENT_AT)
    self.assertEqual((c['entityA'], c['entityB']), (cubic['h'], apart['h']))
    self.assertEqual(slvs.tangent(2, circle, cubic, wp)['type'], T.CUBIC_CIRCLE_TANGENT)
    self.assertEqual(slvs.tangent(2, cubic, arc, wp)['type'], T.CUBIC_CIRCLE_TANGENT)
    self.assertEqual(slvs.tangent(2, cubic, other, wp)['type'], T.CUBIC_CUBIC_TANGENT)
    self.assertEqual(slvs.tangent_anywhere(2, cubic, at_end, wp)['type'], T.CUBIC_LINE_TANGENT_AT)
    c = slvs.perpendicular(2, apart, cubic, wp, False)
    self.assertEqual(c['type'], T.CUBIC_LINE_NORMAL)
    self.assertEqual((c['entityA'], c['entityB']), (cubic['h'], apart['h']))

  def test_params_on_second_solve(self):
    """Each of the four tangent or normal to a cubic, solved twice over, has
    the same freedom the second time, so none of its parameters was left
    out. This passes before their equations come, too."""
    wp, nm = workplane(1, XY)
    cubic, _ = cubic_in(1, wp, ARCH)
    line = slvs.add_line_3d(2, slvs.add_point_3d(2, 2, 4.2, 0.3), slvs.add_point_3d(2, 8, 4.4, -0.2))
    slvs.tangent(2, cubic, line, slvs.E_FREE_IN_3D)
    line = slvs.add_line_3d(2, slvs.add_point_3d(2, 4.5, 2, 0.1), slvs.add_point_3d(2, 5.5, 6, -0.1))
    slvs.perpendicular(2, cubic, line, slvs.E_FREE_IN_3D, False)
    circle = slvs.add_circle(2, nm, slvs.add_point_2d(2, 5, 7, wp), slvs.add_distance(2, 2.5, wp), wp)
    slvs.diameter(2, circle, 5)
    slvs.tangent(2, cubic, circle, wp)
    slvs.tangent(2, cubic, cubic_in(2, wp, OVER_ARCH)[0], wp)
    first = self.assertSolved()
    second = self.assertSolved()
    self.assertEqual(first['dof'], second['dof'])

@skipUnless(environ.get('SLVS_TEST_PENDING'), "the equations of these are still to come")
class CubicPendingTest(CubicCase):
  """Tangent or normal to a cubic anywhere along it. Run with SLVS_TEST_PENDING
  set, once their equations are there."""

  def test_cubic_line_tangent_at_workplane(self):
    """A free line made tangent to a cubic; then held through a point, so that
    it must touch the cubic somewhere else."""
    wp = slvs.add_base_2d(1)
    cubic, _ = cubic_in(1, wp, ARCH)
    a, b = slvs.add_point_2d(2, 2, 4.2, wp), slvs.add_point_2d(2, 8, 4.4, wp)
    c = slvs.tangent(2, cubic, slvs.add_line_2d(2, a, b, wp), wp)
    self.assertEqual(c['type'], slvs.ConstraintType.CUBIC_LINE_TANGENT_AT)
    q = control_points(XY)
    self.assertSolved()
    self.assertLineTangent(q, point_at(a), point_at(b))
    slvs.coincident(2, a, slvs.add_point_2d(1, 1, 6, wp), wp)
    self.assertSolved()
    self.assertNear(distance(point_at(a), (1, 6, 0)), 0)
    self.assertLineTangent(q, point_at(a), point_at(b))

  def test_cubic_line_tangent_at_3d(self):
    wp, _ = workplane(1, TILTED)
    cubic, _ = cubic_in(1, wp, ARCH)
    n = normal_of(TILTED)
    a = slvs.add_point_3d(2, *plus(in_plane(TILTED, 2, 4.2), scaled(n, 0.3)))
    b = slvs.add_point_3d(2, *minus(in_plane(TILTED, 8, 4.4), scaled(n, 0.2)))
    c = slvs.tangent(2, cubic, slvs.add_line_3d(2, a, b), slvs.E_FREE_IN_3D)
    self.assertEqual(c['type'], slvs.ConstraintType.CUBIC_LINE_TANGENT_AT)
    self.assertSolved()
    self.assertLineTangent(control_points(TILTED), point_at(a), point_at(b))

  def test_cubic_line_normal_workplane(self):
    """A line made square to a cubic where it crosses it; then held through a
    point, so that it must cross it somewhere else."""
    wp = slvs.add_base_2d(1)
    cubic, _ = cubic_in(1, wp, ARCH)
    a, b = slvs.add_point_2d(2, 4.5, 2, wp), slvs.add_point_2d(2, 5.5, 6, wp)
    c = slvs.perpendicular(2, cubic, slvs.add_line_2d(2, a, b, wp), wp, False)
    self.assertEqual(c['type'], slvs.ConstraintType.CUBIC_LINE_NORMAL)
    q = control_points(XY)
    self.assertSolved()
    self.assertLineNormal(q, point_at(a), point_at(b))
    slvs.coincident(2, a, slvs.add_point_2d(1, 4, 1, wp), wp)
    self.assertSolved()
    self.assertNear(distance(point_at(a), (4, 1, 0)), 0)
    self.assertLineNormal(q, point_at(a), point_at(b))

  def test_cubic_circle_tangent(self):
    """A circle of a given size made tangent to a cubic; then held to one
    side, so that it must touch the cubic somewhere else."""
    wp, nm = workplane(1, XY)
    cubic, _ = cubic_in(1, wp, ARCH)
    center = slvs.add_point_2d(2, 5, 7, wp)
    circle = slvs.add_circle(2, nm, center, slvs.add_distance(2, 2.5, wp), wp)
    slvs.diameter(2, circle, 5)
    c = slvs.tangent(2, cubic, circle, wp)
    self.assertEqual(c['type'], slvs.ConstraintType.CUBIC_CIRCLE_TANGENT)
    q = control_points(XY)
    self.assertSolved()
    self.assertCircleTangent(q, point_at(center), 2.5)
    slvs.vertical(2, center, wp, slvs.add_point_2d(1, 6.5, 0, wp))
    self.assertSolved()
    self.assertNear(point_at(center)[0], 6.5)
    self.assertCircleTangent(q, point_at(center), 2.5)

  def test_cubic_arc_tangent(self):
    """An arc, which is as good as its whole circle."""
    wp, nm = workplane(1, XY)
    cubic, _ = cubic_in(1, wp, ARCH)
    center, start = slvs.add_point_2d(2, 5, 7, wp), slvs.add_point_2d(2, 2.5, 7, wp)
    arc = slvs.add_arc(2, nm, center, start, slvs.add_point_2d(2, 7.5, 7, wp), wp)
    self.assertEqual(slvs.tangent(2, cubic, arc, wp)['type'], slvs.ConstraintType.CUBIC_CIRCLE_TANGENT)
    self.assertSolved()
    self.assertCircleTangent(control_points(XY), point_at(center),
                             distance(point_at(start), point_at(center)))

  def test_cubic_cubic_tangent_workplane(self):
    """A cubic free to move and bend made tangent to another; then with one
    end held elsewhere, so that they must touch somewhere else."""
    wp = slvs.add_base_2d(1)
    cubic, _ = cubic_in(1, wp, ARCH)
    other, pts = cubic_in(2, wp, OVER_ARCH)
    c = slvs.tangent(2, cubic, other, wp)
    self.assertEqual(c['type'], slvs.ConstraintType.CUBIC_CUBIC_TANGENT)
    q = control_points(XY)
    self.assertSolved()
    self.assertCubicsTangent(q, [point_at(p) for p in pts])
    slvs.coincident(2, pts[0], slvs.add_point_2d(1, 2, 7.5, wp), wp)
    self.assertSolved()
    self.assertNear(distance(point_at(pts[0]), (2, 7.5, 0)), 0)
    self.assertCubicsTangent(q, [point_at(p) for p in pts])
