#Physics simulation
"""
Features included:
- convex shapes (no concave objects)
- static and non-static objects
- collision+impulses including friction and torque
- spring connectors
- hinge connectors
"""
import pygame
import sim2D
import math

pygame.init()

screen = pygame.display.set_mode((830, 630))

running = True

clock = pygame.time.Clock()
delta_time = 0.1
frame_count = 0

objects_2D, connectors_2D = sim2D.initialize_objects()
bounds = (-float("inf"), -float("inf"), float("inf"), float("inf"))  # (left, bottom, right, top) bounds for the simulation

camera_position = [0.0, 0.0]
zoom = 0.7

stop = True
pause = True

contact_points = []  # Initialize contact_points as an empty list

#DEBUGGING
points_to_draw = []

def world_to_screen(position):
    screen_pos = [position[0] + 400, 300 - position[1]]
    screen_pos[0] -= camera_position[0]
    screen_pos[1] += camera_position[1]
    screen_pos[0] *= zoom
    screen_pos[1] *= zoom
    return screen_pos

while running:
    #Handle events
    
    if pause:
        stop = True

    for event in pygame.event.get():
        if event.type == pygame.QUIT:
            running = False
        if event.type == pygame.MOUSEBUTTONDOWN:
            if event.button == 1:
                stop = False
        if event.type == pygame.KEYDOWN:
            if event.key == pygame.K_SPACE:
                pause = not pause

    if not pause:
        stop = False

    if stop:
        continue

    #camera movement
    keys = pygame.key.get_pressed()
    camera_speed = 120.0
    if keys[pygame.K_LEFT] or keys[pygame.K_a]:
        camera_position[0] -= camera_speed * delta_time
    elif keys[pygame.K_RIGHT] or keys[pygame.K_d]:
        camera_position[0] += camera_speed * delta_time
    if keys[pygame.K_UP] or keys[pygame.K_w]:
        if keys[pygame.K_LSHIFT] or keys[pygame.K_RSHIFT]:
            zoom += 0.3 * delta_time
        else:
            camera_position[1] += camera_speed * delta_time
    elif keys[pygame.K_DOWN] or keys[pygame.K_s]:
        if keys[pygame.K_LSHIFT] or keys[pygame.K_RSHIFT]:
            zoom -= 0.3 * delta_time
            if zoom <= 0.0:
                zoom = 0.2
        else:
            camera_position[1] -= camera_speed * delta_time

    screen.fill((0, 0, 0))

    #draw axis
    pygame.draw.line(screen, (255, 255, 255), world_to_screen([-1000, 0]), world_to_screen([1000, 0]), 1)  # X-axis
    pygame.draw.line(screen, (255, 255, 255), world_to_screen([0, 1000]), world_to_screen([0, -1000]), 1)  # Y-axis

    #non-contact forces (gravity, air resistance, etc)
    for obj in objects_2D:
        obj.apply_non_contact_forces()
        obj.integrate_net_force(delta_time)

    #forces applied by connectors
    if frame_count > 0:
        for connector in connectors_2D:
            if connector.get("type") == "spring":
                if not "obj" in connector:
                    continue
                spring = connector.get("obj")
                spring.apply_spring_impulse(objects_2D[spring.obj1_idx], objects_2D[spring.obj2_idx], delta_time)

    #Check for collisions
    for i in range(len(objects_2D)):
        for j in range(i + 1, len(objects_2D)):
            #contact point only provided for circle-poly or circle-circle collisions
            is_colliding, overlap, collision_normal, contact_points = sim2D.check_collision(objects_2D[i], objects_2D[j])
            if is_colliding:
                #fix collisions - return contact points for debugging
                if objects_2D[i].is_circle and objects_2D[j].is_circle:
                    contact_points = sim2D.fix_collision(objects_2D[i], objects_2D[j], overlap, collision_normal, False, contact_points)
                elif objects_2D[i].is_circle or objects_2D[j].is_circle:
                    if objects_2D[i].is_circle:
                        contact_points = sim2D.fix_collision(objects_2D[j], objects_2D[i], overlap, collision_normal, False, contact_points)
                    else:
                        contact_points = sim2D.fix_collision(objects_2D[i], objects_2D[j], overlap, collision_normal, False, contact_points)
                else:
                    contact_points = sim2D.fix_collision(objects_2D[i], objects_2D[j], overlap, collision_normal, True)

                #debug contact points
                for point in contact_points:
                    if point is None or not pause:
                        continue
                    points_to_draw.append(world_to_screen(point['position']))

            #solve hinge connector (if applicable)
            if len(objects_2D[i].connector_idxs) > 0:
                #loop through all connectors in each obj to find a match
                for conn_idx1 in objects_2D[i].connector_idxs:
                    for conn_idx2 in objects_2D[j].connector_idxs:
                        #if the connector is a hinge and the two objs share the same connector
                        if conn_idx1 == conn_idx2 and connectors_2D[conn_idx1].get("type") == "hinge":
                            connectors_2D[conn_idx1].get("obj").solve_hinge(objects_2D[i], objects_2D[j], delta_time)

    #Draw objects + update their positions
    for i in range(len(objects_2D)):
        x, y = world_to_screen(objects_2D[i].position)

        if objects_2D[i].is_circle:
            #Draw a circle for objects with 1 vertex
            radius = objects_2D[i].radius
            rotation = objects_2D[i].rotation
            pygame.draw.circle(screen, (0, 0, 220), (x, y), radius)
            pygame.draw.line(screen, (100, 100, 100), (x, y), (x + radius * math.cos(-rotation), y + radius * math.sin(-rotation)), 2)
        else:
            #Draw a polygon for objects with vertices
            pygame.draw.polygon(screen, (0, 0, 220), [world_to_screen(v) for v in objects_2D[i].transformed_vertices])
        if pause:
            pygame.draw.line(screen, (255, 0, 0), (x, y), (x+objects_2D[i].velocity[0], y-objects_2D[i].velocity[1]), 2)  # Draw velocity vector

        objects_2D[i].update(delta_time, bounds)

    #draw connectors
    for connector in connectors_2D:
        if connector.get("type") == "spring":
            spring = connector.get("obj")
            spring.transform_connection_points(objects_2D[spring.obj1_idx], objects_2D[spring.obj2_idx])
            pygame.draw.line(screen, (0, 255, 0), world_to_screen(spring.obj1_connection_transformed), world_to_screen(spring.obj2_connection_transformed), 5)
        if connector.get("type") == "hinge":
            hinge = connector.get("obj")
            hinge.update_world_anchors(objects_2D[hinge.obj1_idx], objects_2D[hinge.obj2_idx])
            pygame.draw.circle(screen, (0, 255, 0), world_to_screen(hinge.anchor1_world), 4)

    #DEBUG contact points
    for point in points_to_draw:
        pygame.draw.circle(screen, (255, 0, 0), point, 4)
    points_to_draw = []

    pygame.display.flip()

    #Limit the frame rate to 60 FPS and calculate delta time
    delta_time = clock.tick(60) / 1000
    delta_time = max(0.001, min(delta_time, 0.1))

    #fixed delta_time to 1/60 for consistent simulation speed
    delta_time = 1/60

    frame_count += 1

pygame.quit()