import mujoco as mj
from mujoco.glfw import glfw
import numpy as np
import os
import csv
import matplotlib
from PIL import Image
import imageio
from OpenGL.GL import *
from scipy.io import savemat
import copy

'''
This code is to simulate the antenna shape when following the wall at identical wall-body-distance.
choose inital_curvature: True or False to change the antenna straight or natural bending shape
wall_tilt_angle: 60. Unit: degree.
wall_base_distance: 10. Unit: mm. define the wall_body_distance
rest_time: 30. Unit: ms. The antenna starts moving inside the wall at this time. The duration is for settling down from pre-bent

# To run the simulation, firstly wait until the antenna settle down. 
# Then press key "i", the wall will go inside the antenna (wall_base_distance decreases) until to the set value(e.g.10)
# Then press key "s", the wall will go parallel to the antenna keeping the wall_base_distance constant.
'''

inital_curvature = True
save_video = False
wall_tilt_angle = 60
wall_base_distance = 18
rest_time = 30  # time to start moving the wall to the wall_base_distance
save_data_path = 'results/results_for_wallfollowing/demo.csv'
output_file = 'video/wall_following.avi'
xml_path = 'models/models_for_wall_following/opt_wall_exp.xml'
simend = 210
print_camera_config = 0

button_left = False
button_middle = False
button_right = False
lastx = 0
lasty = 0
_overlay = {}

def add_overlay(gridpos, text1, text2):
    if gridpos not in _overlay:
        _overlay[gridpos] = ["", ""]
    _overlay[gridpos][0] += text1 + "\n"
    _overlay[gridpos][1] += text2 + "\n"

def create_overlay(model, data, distance):
    global vel_y
    topleft = mj.mjtGridPos.mjGRID_TOPLEFT
    topright = mj.mjtGridPos.mjGRID_TOPRIGHT
    bottomleft = mj.mjtGridPos.mjGRID_BOTTOMLEFT
    bottomright = mj.mjtGridPos.mjGRID_BOTTOMRIGHT

    add_overlay(
        bottomleft,
        "Restart", 'r',
    )
    add_overlay(
        bottomleft,
        "Initialize", 'i',
    )
    add_overlay(
        bottomleft,
        "Start", 's',
    )

    add_overlay(
        bottomleft,
        "Time", '%.2fms' % data.time,
    )
    add_overlay(
        bottomleft,
        "Wall-base-distance", '%.2f mm' % distance,
    )
    add_overlay(
        bottomleft,
        "Wall y coordinate", '%.2f mm' % data.qpos[1],
    )

def keyboard(window, key, scancode, act, mods):
    global vel_y, pos_x
    if act == glfw.PRESS and key == glfw.KEY_R:
        mj.mj_resetData(model, data)
        mj.mj_forward(model, data)

    if act == glfw.PRESS and key == glfw.KEY_I:
        data.qvel[0] = -0.2
        data.qvel[1] = -0.08

    if act == glfw.PRESS and key == glfw.KEY_S:
        vel = 0.6  # define the parallel moving velocity
        vel_per = 0.1  # define perpendicular moving velocity
        data.qvel[0] = -vel * np.tan(np.deg2rad(wall_tilt_angle)) / (
                    np.tan(np.deg2rad(wall_tilt_angle)) * np.sin(np.deg2rad(wall_tilt_angle)) + np.cos(
                np.deg2rad(wall_tilt_angle)))
        data.qvel[1] = -vel / (np.tan(np.deg2rad(wall_tilt_angle)) * np.sin(np.deg2rad(wall_tilt_angle)) + np.cos(
            np.deg2rad(wall_tilt_angle)))

def init_controller(model, data):
    pass

def controller(model, data):
    pass

def mouse_button(window, button, act, mods):
    global button_left
    global button_middle
    global button_right

    button_left = (glfw.get_mouse_button(
        window, glfw.MOUSE_BUTTON_LEFT) == glfw.PRESS)
    button_middle = (glfw.get_mouse_button(
        window, glfw.MOUSE_BUTTON_MIDDLE) == glfw.PRESS)
    button_right = (glfw.get_mouse_button(
        window, glfw.MOUSE_BUTTON_RIGHT) == glfw.PRESS)
    glfw.get_cursor_pos(window)


def mouse_move(window, xpos, ypos):
    global lastx
    global lasty
    global button_left
    global button_middle
    global button_right
    dx = xpos - lastx
    dy = ypos - lasty
    lastx = xpos
    lasty = ypos
    if (not button_left) and (not button_middle) and (not button_right):
        return
    width, height = glfw.get_window_size(window)
    PRESS_LEFT_SHIFT = glfw.get_key(
        window, glfw.KEY_LEFT_SHIFT) == glfw.PRESS
    PRESS_RIGHT_SHIFT = glfw.get_key(
        window, glfw.KEY_RIGHT_SHIFT) == glfw.PRESS
    mod_shift = (PRESS_LEFT_SHIFT or PRESS_RIGHT_SHIFT)
    if button_right:
        if mod_shift:
            action = mj.mjtMouse.mjMOUSE_MOVE_H
        else:
            action = mj.mjtMouse.mjMOUSE_MOVE_V
    elif button_left:
        if mod_shift:
            action = mj.mjtMouse.mjMOUSE_ROTATE_H
        else:
            action = mj.mjtMouse.mjMOUSE_ROTATE_V
    else:
        action = mj.mjtMouse.mjMOUSE_ZOOM

    mj.mjv_moveCamera(model, action, dx / height,
                      dy / height, scene, cam)

def scroll(window, xoffset, yoffset):
    action = mj.mjtMouse.mjMOUSE_ZOOM
    mj.mjv_moveCamera(model, action, 0.0, -0.05 *
                      yoffset, scene, cam)

dirname = os.path.dirname(__file__)
abspath = os.path.join(dirname + "/" + xml_path)
xml_path = abspath
model = mj.MjModel.from_xml_path(xml_path)
data = mj.MjData(model)
cam = mj.MjvCamera()
opt = mj.MjvOption()
glfw.init()
window = glfw.create_window(1200, 912, "Demo", None, None)
glfw.make_context_current(window)
glfw.swap_interval(1)

# initialize visualization data structures
mj.mjv_defaultCamera(cam)
mj.mjv_defaultOption(opt)
scene = mj.MjvScene(model, maxgeom=10000)
context = mj.MjrContext(model, mj.mjtFontScale.mjFONTSCALE_150.value)
glfw.set_key_callback(window, keyboard)
glfw.set_cursor_pos_callback(window, mouse_move)
glfw.set_mouse_button_callback(window, mouse_button)
glfw.set_scroll_callback(window, scroll)
cam.azimuth = 90
cam.elevation = -90
cam.distance = 73
cam.lookat = np.array([20.8, -1.3, -0.85])
init_controller(model, data)
vel_y = 1
if inital_curvature:
    initial_angles = []
    filename_ic = 'data/initial_shape_wall.csv'
    with open(filename_ic, 'r') as file:
        reader = csv.reader(file)
        for row in reader:
            initial_angles.append(row)
    for i in range(140):
        data.qpos[i + 7] = initial_angles[0][i]

mj.set_mjcb_control(controller)
color_mapping = matplotlib.cm.jet(np.linspace(0, 1, 20))
tip_displacement = 2
frames = []
contactID_geom1 = []
contactID_geom2 = []
stop_initialize = 1
move_initialize = 1
with open(save_data_path, 'w', newline='') as csvfile:
    writer = csv.writer(csvfile)
    while not glfw.window_should_close(window):
        time_prev = data.time
        while (data.time - time_prev < 1.0 / 60.0):
            mj.mj_step(model, data)
        if (data.time >= simend):
            break
        if (data.time >= rest_time) and move_initialize < 1.5:
            v1 = -0.6
            v2 = -0.08
            angle = np.deg2rad(wall_tilt_angle)
            data.qvel[0] = (v1 * np.sin(angle) + v2 * np.cos(angle))
            data.qvel[1] = (v1 * np.cos(angle) - v2 * np.sin(angle))
            move_initialize += 1

        viewport_width, viewport_height = glfw.get_framebuffer_size(
            window)
        viewport = mj.MjrRect(0, 0, viewport_width, viewport_height)
        slope = np.tan(np.deg2rad(90 - wall_tilt_angle))
        distance = np.abs(0 - (slope * (0 - data.qpos[0])) - data.qpos[1]) / np.sqrt(1 + slope ** 2)
        if distance < wall_base_distance and stop_initialize < 1.5:
            data.qvel[0] = 0
            data.qvel[1] = 0
            stop_initialize += 1
            print('stop', stop_initialize)
        create_overlay(model, data, distance)
        if (print_camera_config == 1):
            print('cam.azimuth =', cam.azimuth, ';', 'cam.elevation =', cam.elevation, ';', 'cam.distance = ',
                  cam.distance)
            print('cam.lookat =np.array([', cam.lookat[0], ',', cam.lookat[1], ',', cam.lookat[2], '])')

        # Update scene and render
        mj.mjv_updateScene(model, data, opt, None, cam,
                           mj.mjtCatBit.mjCAT_ALL.value, scene)
        mj.mjr_render(viewport, scene, context)

        writer.writerow(np.append(data.time, data.qpos))
        geom1 = copy.deepcopy(data.contact.geom1)
        geom2 = copy.deepcopy(data.contact.geom2)
        contactID_geom1.append(
            geom1)
        contactID_geom2.append(geom2)
        Color_index = np.round(np.abs(data.qpos[7:]) / 0.03 * 19).astype(int)
        upper_bound = 19
        Color_index = [min(value, upper_bound) for value in Color_index]
        model.geom_rgba[1:] = color_mapping[Color_index]

        # overlay items
        for gridpos, [t1, t2] in _overlay.items():
            mj.mjr_overlay(
                mj.mjtFontScale.mjFONTSCALE_150,
                gridpos,
                viewport,
                t1,
                t2,
                context)

        pixels = np.zeros((viewport_height, viewport_width, 3), dtype=np.uint8)
        glReadPixels(0, 0, viewport_width, viewport_height, GL_RGB, GL_UNSIGNED_BYTE, pixels)
        pixels = np.flipud(pixels)
        frames.append(pixels)

        _overlay.clear()
        glfw.swap_buffers(window)
        glfw.poll_events()

geom1_id = np.array(contactID_geom1, dtype=object)
geom2_id = np.array(contactID_geom2, dtype=object)
glfw.terminate()

# Save the frames as a video
if save_video:
    imageio.mimwrite(output_file, frames, fps=30)

