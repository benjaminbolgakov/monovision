import scipy.stats
import cv2
import numpy as np
import scipy as scipy
from numpy.random import uniform

from monov.particlefilter import *
import monov.printer as printer

#############
# VARIABLES #
#############
# GUI
W, H = 800, 600
WINDOW_NAME = "Particle Filter Demo"

sensor_std_err = 5

#############
# FUNCTIONS #
#############
def create_uniform_particles(x_range, y_range, N):
    particles = np.empty((N, 2))
    particles[:, 0] = uniform(x_range[0], x_range[1], size=N)
    particles[:, 1] = uniform(y_range[0], y_range[1], size=N)
    return particles

def draw_lines(img, points, color):
    """color = (r,g,b)"""
    cv2.polylines(img, [np.int32(points)], isClosed=False, color=color)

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

############
# PROGRAMS #
############
def interactive_pfilter():
    """
    2D interactive demo of particle filter being used
    to determine mouse position inside map.
    """
    np.set_printoptions(threshold=3)
    np.set_printoptions(suppress=True)

def plot_pfilter():
    """
    2D plot illustrating particle filter functionality.
    """
    NUM_PARTICLES = 100
    LANDMARKS = np.array([[5,10], [10, 5], [15, 15]]) # Randomize these?

    particles = [Particle(np.array([0.0, 0.0, 0.0])) for _ in range(NUM_PARTICLES)]
    true_pose = np.array([0.0, 0.0, 0.0])
    traj = [true_pose.copy()]

    for t in range(20):
        control = [1.0, np.deg2rad(10)]
        true_pose = motion_model(true_pose, control)
        traj.append(true_pose.copy())
        measurements = [sense(true_pose, lm) for lm in LANDMARKS]

        for p in particles:
            p.motion_update(control)
            p.sensor_update(measurements)

        particles = resample(particles)

        # Visualization
        plt.clf()
        plt.title("FastSLAM - Step {}".format(t))
        for lm in LANDMARKS:
            plt.plot(lm[0], lm[1], 'gx', markersize=10)
        for p in particles:
            plt.plot(p.pose[0], p.pose[1], 'r.', alpha=0.3)
        pose_est = get_best_estimate(particles)
        plt.plot(pose_est[0], pose_est[1], 'bo')
        plt.plot([p[0] for p in traj], [p[1] for p in traj], 'k--')
        plt.axis("equal")
        plt.pause(0.2)
    plt.show()

def program_pfilter():
    submenu_options = {
        "1": ("Interactive 2D Demo", interactive_pfilter),
        "2": ("Plotting 2D Demo", plot_pfilter)
    }

    while True:
        printer.clear_screen()
        printer.print_menu(submenu_options)
        choice = input("Select: ").strip().lower()
        if choice == 'q':
            break
        elif choice in submenu_options:
            selected = submenu_options[choice][1]
            selected()
        else:
            print("Invalid choice.")
