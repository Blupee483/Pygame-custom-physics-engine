import math
import random
import simMath

#wind CCW
def create_square(size):
    half_size = size / 2
    return [(-half_size, -half_size), (half_size, -half_size), (half_size, half_size), (-half_size, half_size)]
def create_rectangle(base, height):
    half_base = base / 2
    half_height = height / 2
    return [(-half_base, -half_height), (half_base, -half_height), (half_base, half_height), (-half_base, half_height)]
def create_circle(radius):
    return [(radius, 0)] #radius initially stored in x-val of center vertex
def create_equilateral_triangle(r):
    return [(0, r), (r * math.cos(7 * math.pi/6), r * math.sin(7 * math.pi/6)), (r * math.cos(-math.pi/6), r * math.sin(-math.pi/6))]

class Object2D:
    def __init__(self, position, velocity, vertices, mass=1.0, rotation=0.0, angular_velocity=0.0, friction=0.35, restitution=0.5, is_static=False, collisions_on = True):
        self.idx = 0
        self.is_static = is_static
        self.collisions_on = collisions_on
        
        self.position = position
        self.velocity = velocity
        self.mass = mass if mass != 0 else 0.001
        self.inv_mass = 1 / mass

        self.local_vertices = vertices.copy()
        self.transformed_vertices = vertices

        self.rotation = rotation
        self.angular_velocity = angular_velocity
        self.friction = friction
        self.restitution = restitution
        self.is_circle = len(vertices) == 1  # Determine if the object is a circle based on the number of vertices
        self.radius = 0
        if self.is_circle:
            self.radius = vertices[0][0]  # For circles, the first vertex's x-coordinate is the radius
            self.local_vertices = [(0, 0)]  # For circles, we only need a single vertex at the center
        self.centroid = simMath.calcCentroid(vertices) if not self.is_circle else (0, 0)  # Calculate centroid for polygons
        self.fix_vertices_around_centroid()

        self.inertia = self.calculate_inertia()
        self.inv_inertia = 1 / self.inertia if self.inertia != 0 else 0

        if self.is_static:
            self.mass = float("inf")
            self.inv_mass = 0.0
            self.inertia = float("inf")
            self.inv_inertia = 0.0

        self.net_force = [0.0, 0.0]

        self.connector_idxs = [] #empty means no connector attached

        self.update(1/60, (-math.inf, -math.inf, math.inf, math.inf))  # Initial update to set transformed vertices and position

    def update(self, delta_time, bounds):
        if self.is_static:
            #don't move object if it's static
            self.velocity = [0.0, 0.0]
            self.angular_velocity = 0.0

        self.position[0] += self.velocity[0] * delta_time
        self.position[1] += self.velocity[1] * delta_time
        self.rotation += self.angular_velocity * delta_time
        self.rotation %= 2 * math.pi  # Keep rotation within 0 to 2π

        self.transform_vertices()

        self.fix_boundary_collisions(bounds)

    def integrate_net_force(self, dt):
        if self.is_static:
            self.net_force = [0.0, 0.0]
            return
        
        self.velocity[0] += self.net_force[0] * self.inv_mass * dt
        self.velocity[1] += self.net_force[1] * self.inv_mass * dt

        #reset net force
        self.net_force = [0.0, 0.0]

    def apply_force(self, force):
        if self.inv_mass > 0.0:
            self.net_force = simMath.add_vectors(self.net_force, force)

    def apply_non_contact_forces(self, gravity=(0.0, -200.0), drag_coeff=0.0):
        if self.is_static:
            return

        self.apply_force(simMath.multiply_vector_scalar(gravity, self.mass))

        if drag_coeff > 0.0:
            self.apply_force(simMath.multiply_vector_scalar(self.velocity, -drag_coeff))

    def transform_vertices(self):
        if self.is_circle:
            self.transformed_vertices = [(self.position[0], self.position[1])]
            return
        
        for i in range(len(self.transformed_vertices)):
            # Rotate each vertex around the center of the object
            self.transformed_vertices[i] = simMath.rotate_point(self.local_vertices[i], self.rotation)

            # Translate the rotated vertex to the object's position
            self.transformed_vertices[i] = simMath.add_vectors(self.transformed_vertices[i], self.position)

    def fix_vertices_around_centroid(self):
        if self.is_circle:
            return  # No need to fix vertices for circles
        for i in range(len(self.local_vertices)):
            x, y = self.local_vertices[i]
            x -= self.centroid[0]
            y -= self.centroid[1]
            self.local_vertices[i] = (x, y)

    #use point in world; returns world vel at that world point
    def rel_velocity_at_point(self, point):
        # Calculate the relative velocity at a given point in WORLD SPACE on the object
        r = simMath.subtract_vectors(point, self.position)  # Vector from center to point
        tangential_velocity = simMath.cross_vector_scalar(r, self.angular_velocity)  # Perpendicular to r
        return simMath.add_vectors(self.velocity, tangential_velocity)

    def calculate_inertia(self):
        if self.is_circle:
            return 0.5 * self.mass * self.radius * self.radius  # Moment of inertia for a solid disk
        else:
            numerator = 0
            denominator = 0
            for i in range(len(self.local_vertices)):
                v1 = self.local_vertices[i]
                v2 = self.local_vertices[(i + 1) % len(self.local_vertices)]
                numerator += simMath.cross_product(v1, v2) * (simMath.dot_product(v1, v1) + simMath.dot_product(v1, v2) + simMath.dot_product(v2, v2))
                denominator += simMath.cross_product(v1, v2)
            return (self.mass / 6) * (numerator / abs(denominator)) if denominator != 0 else 0

    def fix_boundary_collisions(self, bounds):
        damping_factor = 0.8  # Damping factor for energy loss on collision
        if(self.position[0] < bounds[0]):
            self.velocity[0] *= -damping_factor  # Reverse x-velocity on collision with vertical bounds
            self.position[0] = bounds[0]  # Reset position to the left bound
        if(self.position[0] > bounds[2]):
            self.velocity[0] *= -damping_factor  # Reverse x-velocity on collision with vertical bounds
            self.position[0] = bounds[2]  # Reset position to the right bound

        if(self.position[1] < bounds[1]):
            self.velocity[1] *= -damping_factor  # Reverse y-velocity on collision with horizontal bounds
            self.position[1] = bounds[1]  # Reset position to the bottom bound
        if(self.position[1] > bounds[3]):
            self.velocity[1] *= -damping_factor  # Reverse y-velocity on collision with horizontal bounds
            self.position[1] = bounds[3]  # Reset position to the top bound

class SpringConnector:
    def __init__(self, obj1_idx, obj2_idx, obj1_connection_point, obj2_connection_point, stiffness, equilibrium_len, damping_coeff):
        self.obj1_idx = obj1_idx
        self.obj2_idx = obj2_idx

        #connection points in LOCAL SPACE of their respective objects
        self.obj1_connection_point = obj1_connection_point
        self.obj2_connection_point = obj2_connection_point

        self.stiffness = stiffness
        self.equilibrium_len = equilibrium_len
        self.damping_coeff = damping_coeff

        self.obj1_connection_transformed = [0.0, 0.0]
        self.obj2_connection_transformed = [0.0, 0.0]

    def transform_connection_points(self, obj1, obj2):
        self.obj1_connection_transformed = simMath.rotate_point(self.obj1_connection_point, obj1.rotation)
        self.obj1_connection_transformed = simMath.add_vectors(self.obj1_connection_transformed, obj1.position)
        self.obj2_connection_transformed = simMath.rotate_point(self.obj2_connection_point, obj2.rotation)
        self.obj2_connection_transformed = simMath.add_vectors(self.obj2_connection_transformed, obj2.position)

    def spring_normal_and_len(self):
        #points from obj1 to obj2
        pt1 = self.obj1_connection_transformed
        pt2 = self.obj2_connection_transformed
        r = simMath.subtract_vectors(pt2, pt1)
        r_len = math.hypot(r[0], r[1])
        return simMath.multiply_vector_scalar(r, 1/r_len) if r_len != 0 else [0.0, 0.0], r_len

    def _point_vel(self, obj, r_world):
        return (obj.velocity[0] - obj.angular_velocity * r_world[1],
                obj.velocity[1] + obj.angular_velocity * r_world[0])

    def apply_spring_impulse(self, obj1, obj2, dt):
        self.transform_connection_points(obj1, obj2)
        r, r_len = self.spring_normal_and_len()
        if r_len < 1e-8:
            return
        r1_world = simMath.subtract_vectors(self.obj1_connection_transformed, obj1.position)
        r2_world = simMath.subtract_vectors(self.obj2_connection_transformed, obj2.position)
        x = self.equilibrium_len - r_len #displacement
        v1 = self._point_vel(obj1, r1_world)
        v2 = self._point_vel(obj2, r2_world)
        v_rel = simMath.subtract_vectors(v2, v1)
        closing_speed = simMath.dot_product(v_rel, r)

        force_mag = self.stiffness * x - closing_speed * self.damping_coeff
        f = simMath.multiply_vector_scalar(r, force_mag) #force vec
        impulse = (f[0] * dt, f[1] * dt)

        obj1.velocity[0] -= impulse[0] * obj1.inv_mass
        obj1.velocity[1] -= impulse[1] * obj1.inv_mass
        obj1.angular_velocity -= simMath.cross_product(r1_world, impulse) * obj1.inv_inertia
        obj2.velocity[0] += impulse[0] * obj2.inv_mass
        obj2.velocity[1] += impulse[1] * obj2.inv_mass
        obj2.angular_velocity += simMath.cross_product(r2_world, impulse) * obj2.inv_inertia

class HingeConnector:
    def __init__(self, obj1_idx, obj2_idx, anchor1_local, anchor2_local):
        self.obj1_idx = obj1_idx
        self.obj2_idx = obj2_idx
        self.anchor1_local = anchor1_local
        self.anchor2_local = anchor2_local

        self.anchor1_world = [0.0, 0.0]
        self.anchor2_world = [0.0, 0.0]

    def update_world_anchors(self, obj1, obj2):
        self.anchor1_world = simMath.rotate_point(self.anchor1_local, obj1.rotation)
        self.anchor1_world = simMath.add_vectors(self.anchor1_world, obj1.position)
        self.anchor2_world = simMath.rotate_point(self.anchor2_local, obj2.rotation)
        self.anchor2_world = simMath.add_vectors(self.anchor2_world, obj2.position)

    def solve_hinge(self, obj1, obj2, dt, beta = 0.15):
        self.update_world_anchors(obj1, obj2)
        r1_world = simMath.subtract_vectors(self.anchor1_world, obj1.position)
        r2_world = simMath.subtract_vectors(self.anchor2_world, obj2.position)
        v_anchor1 = obj1.rel_velocity_at_point(self.anchor1_world)
        v_anchor2 = obj2.rel_velocity_at_point(self.anchor2_world)
        v_rel = simMath.subtract_vectors(v_anchor2, v_anchor1)
        pos_err = simMath.subtract_vectors(self.anchor2_world, self.anchor1_world)

        r1x, r1y = r1_world
        r2x, r2y = r2_world
        inv_m = obj1.inv_mass + obj2.inv_mass
        inv_i1 = obj1.inv_inertia
        inv_i2 = obj2.inv_inertia
        a = inv_m + (r1y * r1y) * inv_i1 + (r2y * r2y) * inv_i2
        d = inv_m + (r1x * r1x) * inv_i1 + (r2x * r2x) * inv_i2
        b = -(r1y * r1x) * inv_i1 - (r2y * r2x) * inv_i2

        det = a * d - b * b
        if abs(det) > 1e-12:
            bias_x = beta / dt * pos_err[0]
            bias_y = beta / dt * pos_err[1]
            rhs_x = -(v_rel[0] + bias_x)
            rhs_y = -(v_rel[1] + bias_y)

            inv_det = 1.0 / det
            lam_x = inv_det * (d * rhs_x - b * rhs_y)
            lam_y = inv_det * (-b * rhs_x + a * rhs_y)

            #apply impulses
            obj1.velocity[0] -= lam_x * obj1.inv_mass
            obj1.velocity[1] -= lam_y * obj1.inv_mass
            obj1.angular_velocity -= (r1x * lam_y - r1y * lam_x) * obj1.inv_inertia
            obj2.velocity[0] += lam_x * obj2.inv_mass
            obj2.velocity[1] += lam_y * obj2.inv_mass
            obj2.angular_velocity += (r2x * lam_y - r2y * lam_x) * obj2.inv_inertia

def check_collision(obj1, obj2):
    if not obj1.collisions_on or not obj2.collisions_on:
        #don't check collisions on objects with it disabled
        return False, 0, (0, 0), None
    
    if obj1.is_static and obj2.is_static:
        #don't check static on static collisions
        return False, 0, (0, 0), None
    
    if obj1.is_circle and obj2.is_circle:
        #circle to circle collisions
        return check_circle_collision(obj1, obj2)
        
    elif obj1.is_circle or obj2.is_circle:
        #poly to circle collisions
        circle_obj = obj1 if obj1.is_circle else obj2
        poly_obj = obj1 if not obj1.is_circle else obj2
        return check_poly_circle_collision(poly_obj, circle_obj.position, circle_obj.radius)

    #Seperation of axis theorem for polygon collisions
    axes = []

    for obj in [obj1, obj2]:
        if obj.is_circle:
            continue  # Skip circles for polygon collision detection

        num_vertices = len(obj.transformed_vertices)
        for i in range(num_vertices):
            p1 = obj.transformed_vertices[i]
            p2 = obj.transformed_vertices[(i + 1) % num_vertices]
            edge = (p2[0] - p1[0], p2[1] - p1[1])
            normal = simMath.normalize((-edge[1], edge[0]))  # Perpendicular vector
            axes.append(normal)

    min_overlap = float('inf')
    collision_normal = (0, 0)
    for axis in axes:
        min1, max1 = project_polygon(axis, obj1)
        min2, max2 = project_polygon(axis, obj2)

        if max1 < min2 or max2 < min1:
            return False, 0, (0, 0), None  # No overlap on this axis, so no collision

        overlap = min(max1, max2) - max(min1, min2)
        if overlap < min_overlap:
            min_overlap = overlap
            collision_normal = axis

    #reorient the collision normal to point from obj1 to obj2
    center_dir = simMath.subtract_vectors(obj2.position, obj1.position)
    if simMath.dot_product(center_dir, collision_normal) < 0:
        collision_normal = (-collision_normal[0], -collision_normal[1])
    return True, min_overlap, collision_normal, None  # Overlap on all axes, so collision detected

def check_circle_collision(obj1, obj2):
    dx = obj2.position[0] - obj1.position[0]
    dy = obj2.position[1] - obj1.position[1]
    distance_squared = dx * dx + dy * dy
    radius_sum = obj1.radius + obj2.radius

    if distance_squared > radius_sum * radius_sum:
        return False, 0, (0, 0), None
    
    dist = math.sqrt(distance_squared)
    overlap = radius_sum - dist
    if dist > 1e-8:
        collision_normal = simMath.normalize((dx, dy))
    else:
        collision_normal = (1.0, 0.0)

    #midpoint of overlap
    contact_dist = obj1.radius + 0.5 * overlap
    contact_point = simMath.add_vectors(obj1.position, simMath.multiply_vector_scalar(collision_normal, contact_dist))
    return True, overlap, collision_normal, [{"position":contact_point, "penetration_depth":overlap}]

def check_poly_circle_collision(poly_obj, circle_pos, circle_radius):
    verts = poly_obj.transformed_vertices
    n = len(verts)

    closest_p = None
    min_dist_sqr = float("inf")

    for i in range(n):
        a = verts[i]
        b = verts[(i + 1) % n]
        cand = simMath.closest_point_on_segment(circle_pos, a, b)
        d = simMath.subtract_vectors(circle_pos, cand)
        d_sqr = simMath.dot_product(d, d)
        if d_sqr < min_dist_sqr:
            min_dist_sqr = d_sqr
            closest_p = cand

    inside = simMath.point_in_convex_polygon(circle_pos, verts)
    dist = math.sqrt(min_dist_sqr)

    if not inside and dist > circle_radius:
        return False, 0, (0, 0), None

    if inside:
        #push circle center out along vector from closest boundary point
        if dist > 1e-8:
            normal_poly_to_circle = simMath.subtract_vectors(circle_pos, closest_p)
            normal_poly_to_circle = simMath.multiply_vector_scalar(normal_poly_to_circle, 1/dist)
        else:
            cx = sum(v[0] for v in verts) / n
            cy = sum(v[0] for v in verts) / n
            vx, vy = circle_pos[0] - cx, circle_pos[1] - cy
            vlen = math.hypot(vx, vy) or 1.0
            normal_poly_to_circle = simMath.multiply_vector_scalar((vx, vy), 1/vlen)
        penetration = circle_radius + dist
        contact_point = [{"position":closest_p, "penetration_depth":penetration}]
    else:
        if dist > 1e-8:
            normal_poly_to_circle = simMath.subtract_vectors(circle_pos, closest_p)
            normal_poly_to_circle = simMath.multiply_vector_scalar(normal_poly_to_circle, 1/dist)
        else:
            normal_poly_to_circle = (0.0, -1.0)
        penetration = circle_radius - dist
        contact_point = [{"position":closest_p, "penetration_depth":penetration}]

    return True, penetration, normal_poly_to_circle, contact_point

def fix_collision(obj1, obj2, overlap, collision_normal, generate_points, contact_points=None):
    #calculate impulse based on the collision normal and the relative velocity of the objects
    collision_normal = simMath.normalize(collision_normal)

    if generate_points:
        ref_edge, inc_edge, ref_normal = find_reference_and_incident_faces(obj1, obj2, collision_normal)
        contact_points = generate_poly_contact_points(ref_edge, inc_edge, ref_normal)

    solve_collision_impulses(obj1, obj2, collision_normal, contact_points)

    #push objects out of each other
    slop = 0.01  # Allowable penetration before correction
    correction = max(overlap - slop, 0.0) / (obj1.inv_mass + obj2.inv_mass)
    correction *= 0.8  # Apply a correction factor to avoid jittering
    obj1.position[0] -= (correction * obj1.inv_mass) * collision_normal[0]
    obj1.position[1] -= (correction * obj1.inv_mass) * collision_normal[1]
    obj2.position[0] += (correction * obj2.inv_mass) * collision_normal[0]
    obj2.position[1] += (correction * obj2.inv_mass) * collision_normal[1]

    #print(f"obj1 position: {obj1.position}, obj2 position: {obj2.position}, overlap: {overlap}, collision_normal: {collision_normal}")
    #print(f"contact points: {contact_points}")
    #print("-----------------------------------")
    return contact_points

def solve_collision_impulses(obj1, obj2, collision_normal, contact_points):
    #Impulse resolution for polygon collisions based on contact points

    restitution = min(obj1.restitution, obj2.restitution)  # Use the minimum restitution of the two objects
    friction_coefficient = math.sqrt(max(0.0, obj1.friction) * max(0.0, obj2.friction))

    for point in contact_points:
        if point is None:
            continue

        contact_point = point['position']
        v_rel = simMath.subtract_vectors(obj2.rel_velocity_at_point(contact_point), obj1.rel_velocity_at_point(contact_point))
        v_n = simMath.dot_product(v_rel, collision_normal)
        r1 = simMath.subtract_vectors(contact_point, obj1.position)
        r2 = simMath.subtract_vectors(contact_point, obj2.position)
        j_n = 0.0

        #normal collision impulse
        if v_n < 0.0:
            r1_cross_n = simMath.cross_product(r1, collision_normal)
            r2_cross_n = simMath.cross_product(r2, collision_normal)
            k_normal = obj1.inv_mass + obj2.inv_mass + (r1_cross_n ** 2) * obj1.inv_inertia + (r2_cross_n ** 2) * obj2.inv_inertia

            if k_normal > 0.0:
                e = 0.0 if abs(v_n) < 1.0 else restitution
                j_n = -(1 + e) * v_n / k_normal
                impulse_normal = simMath.multiply_vector_scalar(collision_normal, j_n)

                obj1.velocity[0] -= (impulse_normal[0]) * obj1.inv_mass
                obj1.velocity[1] -= (impulse_normal[1]) * obj1.inv_mass
                obj1.angular_velocity -= simMath.cross_product(r1, impulse_normal) * obj1.inv_inertia  # Update angular velocity based on impulse
                obj2.velocity[0] += (impulse_normal[0]) * obj2.inv_mass
                obj2.velocity[1] += (impulse_normal[1]) * obj2.inv_mass
                obj2.angular_velocity += simMath.cross_product(r2, impulse_normal) * obj2.inv_inertia  # Update angular velocity based on impulse

        #tangent friction impulse
        v_rel = simMath.subtract_vectors(obj2.rel_velocity_at_point(contact_point), obj1.rel_velocity_at_point(contact_point)) #recalc v_rel

        v_tangent = simMath.subtract_vectors(v_rel, simMath.multiply_vector_scalar(collision_normal, simMath.dot_product(v_rel, collision_normal)))
        v_tan_len = math.hypot(v_tangent[0], v_tangent[1])
        if v_tan_len > 1e-8:
            tangent = simMath.multiply_vector_scalar(v_tangent, 1/v_tan_len)
        else:
            tangent = (-collision_normal[1], collision_normal[0])
        
        r1_cross_tan = simMath.cross_product(r1, tangent)
        r2_cross_tan = simMath.cross_product(r2, tangent)
        k_tangent = obj1.inv_mass + obj2.inv_mass + (r1_cross_tan ** 2) * obj1.inv_inertia + (r2_cross_tan ** 2) * obj2.inv_inertia

        if k_tangent > 0.0 and j_n > 0.0:
            j_tangent = -simMath.dot_product(v_rel, tangent) / k_tangent
            
            max_friction = friction_coefficient * j_n
            j_tangent = max(-max_friction, min(j_tangent, max_friction))

            impulse_tangent = simMath.multiply_vector_scalar(tangent, j_tangent)

            obj1.velocity[0] -= (impulse_tangent[0]) * obj1.inv_mass
            obj1.velocity[1] -= (impulse_tangent[1]) * obj1.inv_mass
            obj1.angular_velocity -= simMath.cross_product(r1, impulse_tangent) * obj1.inv_inertia  # Update angular velocity based on impulse
            obj2.velocity[0] += (impulse_tangent[0]) * obj2.inv_mass
            obj2.velocity[1] += (impulse_tangent[1]) * obj2.inv_mass
            obj2.angular_velocity += simMath.cross_product(r2, impulse_tangent) * obj2.inv_inertia  # Update angular velocity based on impulse

def generate_poly_contact_points(ref_edge, inc_edge, ref_normal, min_penetration = 1e-4):
    #generate poly-poly contact point(s)
    u = simMath.normalize(simMath.subtract_vectors(ref_edge[1], ref_edge[0]))
    neg_u = (-u[0], -u[1])

    clipped_points = simMath.clip_segment_halfplane(inc_edge[0], inc_edge[1], u, ref_edge[0])
    if len(clipped_points) < 2:
        return []
    
    clipped_points = simMath.clip_segment_halfplane(clipped_points[0], clipped_points[1], neg_u, ref_edge[1])
    if len(clipped_points) == 0:
        return []

    #print(f"clipped points: {clipped_points}")

    contact_points = []
    for point in clipped_points:
        rel = simMath.subtract_vectors(point, ref_edge[0])
        separation = simMath.dot_product(rel, ref_normal)
        penetration = -separation
        #print(f"point: {point}, separation: {separation}, rel: {rel}, ref_plane_point: {ref_plane_point}")
        if penetration > min_penetration:
            contact_points.append({"position": point, "penetration_depth": penetration})

    return contact_points

def get_outward_edge_normal(a, b, center):
    dx = b[0] - a[0]
    dy = b[1] - a[1]
    n = simMath.normalize((dy, -dx))
    mid = ((a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5)
    outward_hint = simMath.subtract_vectors(mid, center)
    if simMath.dot_product(n, outward_hint) < 0.0:
        n = (-n[0], -n[1])
    return n

def find_reference_and_incident_faces(obj1, obj2, collision_normal):
    verts_a = obj1.transformed_vertices
    verts_b = obj2.transformed_vertices

    ref_face_idx = -1
    best_ref_dot = float('-inf')
    for i in range(len(verts_a)):
        a = verts_a[i]
        b = verts_a[(i + 1) % len(verts_a)]
        n = get_outward_edge_normal(a, b, obj1.position)

        d = simMath.dot_product(n, collision_normal)
        if d > best_ref_dot:
            best_ref_dot = d
            ref_face_idx = i

    inc_face_idx = -1
    best_inc_dot = float('inf')
    for i in range(len(verts_b)):
        a = verts_b[i]
        b = verts_b[(i + 1) % len(verts_b)]
        n = get_outward_edge_normal(a, b, obj2.position)

        d = simMath.dot_product(n, collision_normal)
        if d < best_inc_dot:
            best_inc_dot = d
            inc_face_idx = i

    ref_edge = (verts_a[ref_face_idx], verts_a[(ref_face_idx + 1) % len(verts_a)])
    inc_edge = (verts_b[inc_face_idx], verts_b[(inc_face_idx + 1) % len(verts_b)])
    ref_normal = get_outward_edge_normal(ref_edge[0], ref_edge[1], obj1.position)
    #print_line(ref_edge, "ref edge:")
    #print_line(inc_edge, "inc edge:")
    return ref_edge, inc_edge, ref_normal

def print_line(line, msg):
    print(msg)
    print(f"Edge from {line[0][0]}, {line[0][1]} to {line[1][0]}, {line[1][1]}")

def project_polygon(axis, obj):
    if obj.is_circle:
        # Project circle onto axis
        center_projection = (obj.position[0] * axis[0] + obj.position[1] * axis[1]) / (axis[0]**2 + axis[1]**2)
        radius = obj.local_vertices[0][0]
        return center_projection - radius, center_projection + radius

    min_proj = float('inf')
    max_proj = float('-inf')

    for vertex in obj.transformed_vertices:
        # Translate vertex to world position
        projection = (vertex[0] * axis[0] + vertex[1] * axis[1]) / (axis[0]**2 + axis[1]**2)
        min_proj = min(min_proj, projection)
        max_proj = max(max_proj, projection)

    return min_proj, max_proj

def initialize_objects():
    # Initialize a list of objects and connectors in 2D space
    objects = []
    connectors = []

    #falling objects
    objects.append(Object2D([200.0, 400.0], [0.0, 0.0], [[0.0, 40.0], [-30.1, 35.0], [-10.0, -10.0], [23.0, 0.0], [23.0, 12.0]], mass = 5.0, restitution = 0.9)) #starting shape
    objects.append(Object2D([200.0, 200.0], [0.0, 0.0], create_square(40.0), mass = 5.0)) #starting square

    #triangle - first collisions
    objects.append(Object2D([200.0, 110.0], [0.0, 0.0], [[0.0, 50.0], [-70.0, 0.0], [0.0, 0.0]], is_static = True))

    #seesaw
    objects.append(Object2D([50.0, 30.0], [0.0, 0.0], create_circle(1.0), is_static = True, collisions_on = False))
    objects.append(Object2D([50.0, 30.0], [0.0, 0.0], create_rectangle(200.0, 20.0), restitution = 0.2, friction = 0.2))
    connectors.append(create_connector(objects, 0, "hinge", HingeConnector(3, 4, [0.0, 0.0], [0.0, 0.0])))

    #right spring system
    objects.append(Object2D([175.0, -100.0], [0.0, 0.0], create_square(20.0), is_static = True))
    objects.append(Object2D([325.0, -100.0], [0.0, 0.0], create_square(20.0), is_static = True))
    objects.append(Object2D([250.0, -130], [0.0, 0.0], create_rectangle(100.0, 20.0))) #obj idx = 7

    m_eff = simMath.compute_effective_mass_2d(objects[5], objects[7], [0.0, 0.0], [-50.0, 10.0], simMath.normalize([250.0-175.0, -130.0+100.0]))
    k, c = simMath.suggest_k_and_c(m_eff, 1/60, zeta = 0.8)
    eq_len = math.hypot(250.0-175.0, -130.0+100.0)
    connectors.append(create_connector(objects, 1, "spring", SpringConnector(5, 7, [0.0, 0.0], [-50.0, 10.0], k-70.0, eq_len, c)))
    m_eff = simMath.compute_effective_mass_2d(objects[6], objects[7], [0.0, 0.0], [50.0, 10.0], simMath.normalize([250.0-325.0, -130.0+100.0]))
    k, c = simMath.suggest_k_and_c(m_eff, 1/60, zeta = 0.8)
    eq_len = math.hypot(250.0-325.0, -130.0+100.0)
    connectors.append(create_connector(objects, 2, "spring", SpringConnector(6, 7, [0.0, 0.0], [50.0, 10.0], k-70.0, eq_len, c)))

    #left hinge system
    objects.append(Object2D([-100.0, -150.0], [0.0, 0.0], create_square(30.0), is_static = True))
    objects.append(Object2D([50.0, -150.0], [0.0, 0.0], create_square(30.0), is_static = True))

    objects.append(Object2D([-100.0, -140.0], [0.0, 0.0], create_rectangle(150.0, 20.0))) #obj idx = 10
    objects.append(Object2D([50.0, -140.0], [0.0, 0.0], create_rectangle(150.0, 20.0))) #obj idx = 11
    connectors.append(create_connector(objects, 3, "hinge", HingeConnector(10, 11, [75.0, 10.0], [-75.0, 10.0])))

    #bottom
    objects.append(Object2D([100.0, -800.0], [0.0, 0.0], create_rectangle(2000.0, 50.0), is_static = True, friction = 0.6))
    objects.append(Object2D([-85.0, -720.0], [0.0, 0.0], [[0.0, 200.0], [-40.0, 0.0], [0.0, 0.0]]))
    objects.append(Object2D([500.0, -760.0], [0.0, 0.0], create_rectangle(50.0, 30.0), friction = 0.6))
    objects.append(Object2D([500.0, -730.0], [0.0, 0.0], create_rectangle(45.0, 30.0), friction = 0.6))
    objects.append(Object2D([500.0, -700.0], [0.0, 0.0], create_rectangle(40.0, 30.0), friction = 0.6))
    objects.append(Object2D([500.0, -670.0], [0.0, 0.0], create_rectangle(35.0, 30.0), friction = 0.6))

    #part of left hinge system
    m_eff = simMath.compute_effective_mass_2d(objects[10], objects[8], [0.0, -10.0], [0.0, 15.0], [0.0, -1.0])
    k, c = simMath.suggest_k_and_c(m_eff, 1/60, zeta = 0.8)
    eq_len = 0.0
    connectors.append(create_connector(objects, 2, "spring", SpringConnector(10, 8, [0.0, -10.0], [0.0, 15.0], 10.0, eq_len, c)))

    #update object indexes
    for i in range(len(objects)):
        objects[i].idx = i
    return objects, connectors

#use this to create connectors
def create_connector(objects_list, connector_idx, _type, connector):
    obj1 = objects_list[connector.obj1_idx]
    obj2 = objects_list[connector.obj2_idx]
    obj1.connector_idxs.append(connector_idx)
    obj2.connector_idxs.append(connector_idx)
    return{"type": _type, "obj": connector}