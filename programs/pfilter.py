import numpy as np
import scipy as scipy
from numpy.random import uniform
import scipy.stats
import cv2

# GUI
W, H = 800, 600
WINDOW_NAME = "Particle Filter Demo"

sensor_std_err = 5

def create_uniform_particles(x_range, y_range, N):
    particles = np.empty((N, 2))
    particles[:, 0] = uniform(x_range[0], x_range[1], size=N)
    particles[:, 1] = uniform(y_range[0], y_range[1], size=N)
    return particles

def draw_lines(img, points, color):
    """color = (r,g,b)"""
    cv2.polylines(img, [np.int32(points)], isClosed=False, color=color))

def draw_camera(img, center, color):
    ctrx, ctry = center[0,0], center[0,1]
    cv2.line(img, (ctrx - 5, ctry - 5), (ctrx + 5, ctry + 5), color, 2, cv2.LINE_AA)
    cv2.line(img, (ctrx + 5, ctry - 5), (ctrx - 5, ctry + 5), color, 2, cv2.LINE_AA)

def input_callback(event, x, y, flags):
    global center, trajectory, prev_x, prev_y, zs
    center = np.array([x,y])
    trajectory = np.vstack((trajectory, np.array([x,y])))

    if prev_x > 0:
        heading = np.arctan2(np.array([y-prev_y]), np.array([prev_x-x]))
        if heading > 0:
            heading =- (heading-np.pi)
        else:
            heading =- (np.pi+heading)

        distance = np.linalg.norm(np.array([[prev_x,prev_y]]) - np.array([[x,y]]), axis=1)
        std = np.array([2,4])
        u = np.array([heading, distance])
        predict(particles, u, std, dt=1)
        zs = (np.linalg.norm(landmarks - center, axis=1) + (np.random.randn(NL) * sensor_std_err))
        update(particles, weights, z=zs, R=50, landmarks=landmarks)

        indx = resample(weights)
        resample_from_index(particles, weights, indx)

    prev_x = x
    prev_y = y

def run_pfilter():
    np.set_printoptions(threshold=3)
    np.set_printoptions(suppress=True)
