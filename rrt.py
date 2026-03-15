#!/usr/bin/env python3

import rospy
import random
import math
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point
from ca2_ttk4192.srv import isThroughObstacle, isThroughObstacleRequest, isInObstacle, isInObstacleRequest, positionControl, positionControlRequest


point_in_obstacle_service = rospy.ServiceProxy('point_in_obstacle', isInObstacle)


def isInObstacle(vex, radius):

    vex_pos = Point(vex[0], vex[1], 0.0)

    request = isInObstacleRequest(vex_pos, radius)
    response = point_in_obstacle_service(request)

    return response



path_through_obstacle_service = rospy.ServiceProxy('path_through_obstacle', isThroughObstacle)

def isThruObstacle(p0, p1, radius):

    p0_pos = Point(p0[0], p0[1], 0.0)
    p1_pos = Point(p1[0], p1[1], 0.0)

    request = isThroughObstacleRequest(p0_pos, p1_pos, radius)
    response = path_through_obstacle_service(request)

    return response

def get_marker(type, pos, size, color, identity):

    marker = Marker()
    marker.header.frame_id = "map"
    marker.type = type
    marker.id = identity
    marker.pose.position.x = pos[0]
    marker.pose.position.y = pos[1]
    marker.pose.position.z = 0.0
    marker.pose.orientation.w = 1.0
    marker.action = Marker.ADD

    marker.scale.x = size
    marker.scale.y = size
    marker.scale.z = 0.001
    marker.color.a = 1.0
    marker.color.r = color[0]
    marker.color.g = color[1]
    marker.color.b = color[2]

    return marker


def get_edge_as_marker(first_point, second_point, color, identity, thickness=0.025):

    edge_marker = get_marker(Marker.LINE_STRIP, [0,0], thickness, color, identity)
    
    p0_point = Point(first_point[0], first_point[1], 0.0)
    p1_point = Point(second_point[0], second_point[1], 0.0)
    edge_marker.points.append(p0_point)
    edge_marker.points.append(p1_point)
    
    return edge_marker

def distance(a, b):
    return math.sqrt((a[0]-b[0])**2 + (a[1]-b[1])**2)

def nearest(vertices, point):
    return min(vertices, key=lambda v: distance(v, point))

def steer(from_node, to_point, step):
    d = distance(from_node, to_point)
    if d < step:
        return to_point
    theta = math.atan2(to_point[1]-from_node[1], to_point[0]-from_node[0])
    return (from_node[0] + step*math.cos(theta), from_node[1] + step*math.sin(theta))

if __name__ == '__main__':

    rospy.init_node('RRT')
    rospy.wait_for_service('point_in_obstacle')
    rospy.wait_for_service('path_through_obstacle')
    rospy.sleep(3.0)
    startpos = (0.0, 0.0)
    endpos = (4.5, 5.0)

    obstacle_radius = 0.3
    step_size = 0.5
    max_iterations = 2000

    tree_publisher = rospy.Publisher('tree_marker', MarkerArray, queue_size=10)
    tree_marker = MarkerArray()
    marker_identity = 0

    vertices = [startpos]
    parent = {startpos: None}

    path = None
    for i in range(max_iterations):
        rand = (random.uniform(-1, 6), random.uniform(-1, 10))
        near = nearest(vertices, rand)
        new = steer(near, rand, step_size)
        if i % 100 == 0:
            print(f"Iteration {i}")
        if isInObstacle(list(new), obstacle_radius).inObstacle:
            continue
        if isThruObstacle(list(near), list(new), obstacle_radius).throughObstacle:
            continue

        vertices.append(new)
        parent[new] = near

        edge_color = [204/256, 121/256, 167/256]
        edge_marker = get_edge_as_marker(list(near), list(new), edge_color, marker_identity)
        marker_identity += 1
        tree_marker.markers.append(edge_marker)

        if distance(new, endpos) < step_size:
            parent[endpos] = new
            vertices.append(endpos)
            path = []
            node = endpos
            while node is not None:
                path.append(node)
                node = parent[node]
            path.reverse()
            break

    start_marker = get_marker(Marker.CUBE, list(startpos), 0.2, [0/256, 158/256, 115/256], marker_identity)
    marker_identity += 1
    end_marker = get_marker(Marker.CUBE, list(endpos), 0.2, [213/256, 94/256, 0/256], marker_identity)
    marker_identity += 1
    tree_marker.markers.append(start_marker)
    tree_marker.markers.append(end_marker)

    rospy.Rate(0.5).sleep()
    tree_publisher.publish(tree_marker)

    if path:
        position_control = rospy.ServiceProxy('/position_control', positionControl)
        for position in path:
            rospy.wait_for_service('/position_control')
            request = Point(position[0], position[1], 0.0)
            position_control(request)
