"""Вибір місць для випадкових перешкод: на шляху дрона, не в стіні, не перекриваючи прохід."""
from drone_nav.core import obstacles as ob
from drone_nav.core.planning import plan_leg
from drone_nav.core.world_walls import walls_to_grid


def known_grid(walls, placed, resolution):
    grid = walls_to_grid(walls, resolution)
    for o in placed:
        grid.set_rect(*o.bounds())
    return grid


def route_points(grid, start, targets, margin, max_goal_shift):
    """Повний шлях через усі цілі або None, якщо якийсь відрізок непрохідний."""
    points, position = [start], start
    for i, target in enumerate(targets):
        nxt = targets[i + 1] if i + 1 < len(targets) else None
        leg = plan_leg(grid, position, target, margin=margin, max_goal_shift=max_goal_shift,
                       next_xy=nxt)
        if not leg.found:
            return None
        points += leg.points[1:]
        position = leg.goal
    return points


def clear_of_walls(walls, candidate, resolution, gap=0.3):
    """Перешкода не торкається стін і лишає щілину не менше gap."""
    grid = walls_to_grid(walls, resolution).inflated(gap)
    x0, y0, x1, y1 = candidate.bounds()
    c0, r0 = grid.world_to_cell(x0, y0)
    c1, r1 = grid.world_to_cell(x1, y1)
    return not any(grid.is_blocked((c, r)) for c in range(c0, c1 + 1) for r in range(r0, r1 + 1))


def place_static(walls, start, targets, count, seed, margin, resolution=0.1, max_goal_shift=1.0):
    path = route_points(known_grid(walls, [], resolution), start, targets, margin, max_goal_shift)
    if path is None:
        return []

    def accept(candidate, placed):
        return (clear_of_walls(walls, candidate, resolution) and
                route_points(known_grid(walls, placed + [candidate], resolution),
                             start, targets, margin, max_goal_shift) is not None)

    return ob.generate(path, count, seed, keep_away=[start] + list(targets), accept=accept)


def place_dynamic(walls, placed, position, target, targets, seed, margin, resolution=0.1,
                  ahead=(2.0, 4.5), max_goal_shift=1.0):
    """Одна перешкода на шляху попереду дрона (2-4.5 м уздовж шляху), шлях лишається прохідним."""
    grid = known_grid(walls, placed, resolution)
    leg = plan_leg(grid, position, target, margin=margin, max_goal_shift=max_goal_shift)
    if not leg.found:
        return None
    segment = ob.subpath(leg.points, ahead[0], min(ahead[1], leg.length - 1.5))
    if len(segment) < 2:
        return None

    def accept(candidate, _placed):
        return (clear_of_walls(walls, candidate, resolution) and
                plan_leg(known_grid(walls, placed + [candidate], resolution), position, target,
                         margin=margin, max_goal_shift=max_goal_shift).found)

    found = ob.generate(segment, 1, seed, keep_away=[position, target] + list(targets),
                        accept=accept, lateral_jitter=0.2)
    return found[0] if found else None
