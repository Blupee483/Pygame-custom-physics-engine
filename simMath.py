import math

def calcCentroid(vertices):
    area = calcSignedArea(vertices)
    n = len(vertices)
    centroid_x = 0
    centroid_y = 0
    for i in range(n):
        x0, y0 = vertices[i]
        x1, y1 = vertices[(i + 1) % n]
        centroid_x += (x0 + x1) * (x0 * y1 - x1 * y0)
        centroid_y += (y0 + y1) * (x0 * y1 - x1 * y0)
    centroid_x /= (6 * area)
    centroid_y /= (6 * area)
    return (centroid_x, centroid_y)

def calcSignedArea(vertices):
    area = 0
    n = len(vertices)
    for i in range(n):
        x0, y0 = vertices[i]
        x1, y1 = vertices[(i + 1) % n]
        area += (x0 * y1 - x1 * y0)
    return area / 2

def normalize(vector):
    length = (vector[0] ** 2 + vector[1] ** 2) ** 0.5
    if length == 0:
        return (0, 0)
    return (vector[0] / length, vector[1] / length)

def dot_product(v1, v2):
    return v1[0] * v2[0] + v1[1] * v2[1]

def clip_segment_halfplane(p1, p2, plane_normal, plane_point):
    d1 = dot_product(subtract_vectors(p1, plane_point), plane_normal)
    d2 = dot_product(subtract_vectors(p2, plane_point), plane_normal)

    if d1 >= 0.0 and d2 >= 0.0:
        return [p1, p2]  # Both points are inside
    if d1 < 0.0 and d2 < 0.0:
        return []  # Both points are outside

    if d1 == d2:
        return [p1] if d1 >= 0.0 else [p2]
    t = d1 / (d1 - d2)
    seg = subtract_vectors(p2, p1)
    intersection_point = add_vectors(p1, (t * seg[0], t * seg[1]))

    if d1 >= 0.0:
        return [p1, intersection_point]
    else:
        return [intersection_point, p2]

def closest_point_on_segment(p, a, b):
    ab = subtract_vectors(b, a)
    ab_length_squared = dot_product(ab, ab)
    if ab_length_squared == 0:
        return a  # a and b are the same point
    t = dot_product(subtract_vectors(p, a), ab) / ab_length_squared
    t = max(0, min(1, t))  # Clamp t to the range [0, 1]
    return add_vectors(a, multiply_vector_scalar(ab, t))

def point_in_convex_polygon(point, vertices):
    sign = None
    n = len(vertices)
    for i in range(n):
        v1 = vertices[i]
        v2 = vertices[(i + 1) % n]
        edge = subtract_vectors(v2, v1)
        to_point = subtract_vectors(point, v1)

        cross = cross_product(edge, to_point)

        if cross == 0:
            continue  # Point is on the edge

        current_sign = cross > 0
        if sign is None:
            sign = current_sign
        elif sign != current_sign:
            return False  # Point is outside the polygon
    return True  # Point is inside the polygon

def rotate_point(point, rotation):
    x, y = point
    rotated_x = x * math.cos(rotation) - y * math.sin(rotation)
    rotated_y = x * math.sin(rotation) + y * math.cos(rotation)
    return [rotated_x, rotated_y]

def add_vectors(v1, v2):
    return (v1[0] + v2[0], v1[1] + v2[1])
def subtract_vectors(v1, v2):
    return (v1[0] - v2[0], v1[1] - v2[1])
def multiply_vector_scalar(vector, scalar):
    return (vector[0] * scalar, vector[1] * scalar)
def cross_product(v1, v2):
    return v1[0] * v2[1] - v1[1] * v2[0]
def cross_vector_scalar(vector, scalar):
    return (-scalar * vector[1], scalar * vector[0])

#for springs
def compute_effective_mass_2d(obj1, obj2, r1_world, r2_world, spring_axis):
    # In +y up, 2D cross product r x n = rx * ny - ry * nx
    rn1 = r1_world[0] * spring_axis[1] - r1_world[1] * spring_axis[0]
    rn2 = r2_world[0] * spring_axis[1] - r2_world[1] * spring_axis[0]

    inv_mass_eff = (
        obj1.inv_mass
        + obj2.inv_mass
        + (rn1 * rn1) * obj1.inv_inertia
        + (rn2 * rn2) * obj2.inv_inertia
    )
    if inv_mass_eff <= 1e-12:
        return 0.0
    return 1.0 / inv_mass_eff

def suggest_k_and_c(m_eff, dt, alpha=0.25, zeta=0.85):
    if m_eff <= 0.0 or dt <= 0.0:
        return 0.0, 0.0
    # omega * dt ~= alpha => omega = alpha / dt => k = m_eff * omega^2
    omega = alpha / dt
    k = m_eff * omega * omega
    c = 2.0 * zeta * math.sqrt(k * m_eff)
    return k, c