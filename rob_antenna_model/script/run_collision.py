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
This code is to simulate collision with different objects at different locations in high and low speed.
Input: 
xml_path: the path of .xml MuJoCo model
save_data_path: The path to save csv joints data
collision_speed, collision_location, 
GUI2show: True or False to open the GUI of the simulation
'''

def run_simulation(xml_path, save_data_path, collision_speed, collision_location, GUI2show):
    simend = 3000  # simulation time [ms]
    save_video = False
    save_contact_location = False
    output_file = '../videos/rob_ball_fast.avi'

    print_camera_config = 0
    global lastx
    global lasty
    global button_left
    global button_middle
    global button_right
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

    def create_overlay(model, data):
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
            "Start", 's',
        )

        add_overlay(
            bottomleft,
            "Time", '%.2fms' % data.time,
        )

    def keyboard(window, key, scancode, act, mods):
        pass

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

    abs_path = os.path.abspath(os.path.join(os.path.dirname(__file__), xml_path))
    xml_abspath = abs_path

    model = mj.MjModel.from_xml_path(xml_abspath)
    data = mj.MjData(model)
    cam = mj.MjvCamera()
    opt = mj.MjvOption()

    if GUI2show:
        glfw.init()
        window = glfw.create_window(1200, 912,
                                    '_'.join([str(collision_location), str(collision_speed)]), None,
                                    None)
        glfw.make_context_current(window)
        glfw.swap_interval(1)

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

    # initialize the controller
    init_controller(model, data)
    vel_y = collision_speed
    data.qvel[1] = -vel_y
    pos_x = collision_location
    data.qpos[0] = pos_x
    mj.set_mjcb_control(controller)
    color_mapping = matplotlib.cm.jet(np.linspace(0, 1, 20))
    frames = []
    contactID_geom1 = []
    contactID_geom2 = []
    frame_num = 1

    with open(save_data_path, 'w', newline='') as csvfile:
        writer = csv.writer(csvfile)
        if not GUI2show:
            while True:
                time_prev = data.time
                while (data.time - time_prev < 1.0 / 60.0):
                    mj.mj_step(model, data)
                    data.qvel[1] = -vel_y
                if (data.time >= simend):
                    break
                writer.writerow(
                    np.append(data.time, data.qpos[7:]))
                geom1 = copy.deepcopy(data.contact.geom1)
                geom2 = copy.deepcopy(data.contact.geom2)
                contactID_geom1.append(
                    geom1)
                contactID_geom2.append(geom2)
        else:
            while not glfw.window_should_close(window):
                time_prev = data.time

                while (data.time - time_prev < 1.0 / 60.0):
                    mj.mj_step(model, data)
                    data.qvel[1] = -vel_y
                    data.qpos[0] = pos_x
                if (data.time >= simend):
                    break
                writer.writerow(
                    np.append(data.time, data.qpos[7:]))
                geom1 = copy.deepcopy(data.contact.geom1)
                geom2 = copy.deepcopy(data.contact.geom2)
                contactID_geom1.append(
                    geom1)
                contactID_geom2.append(geom2)
                viewport_width, viewport_height = glfw.get_framebuffer_size(
                    window)
                viewport = mj.MjrRect(0, 0, viewport_width, viewport_height)

                create_overlay(model, data)
                if (print_camera_config == 1):
                    print('cam.azimuth =', cam.azimuth, ';', 'cam.elevation =', cam.elevation, ';', 'cam.distance = ',
                          cam.distance)
                    print('cam.lookat =np.array([', cam.lookat[0], ',', cam.lookat[1], ',', cam.lookat[2], '])')
                mj.mjv_updateScene(model, data, opt, None, cam,
                                   mj.mjtCatBit.mjCAT_ALL.value, scene)
                mj.mjr_render(viewport, scene, context)
                Color_index = np.round(np.abs(data.qpos[7:]) / 0.03 * 19).astype(int);
                upper_bound = 19
                Color_index = [min(value, upper_bound) for value in Color_index]
                model.geom_rgba[1:] = color_mapping[Color_index]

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

    if save_contact_location:
        geom1_id = np.array(contactID_geom1, dtype=object)
        geom2_id = np.array(contactID_geom2, dtype=object)
        data_contactID = {'geom1': geom1_id, 'geom2': geom2_id}
        savemat(save_data_path, data_contactID)

    if GUI2show:
        glfw.terminate()
    mj.mj_resetCallbacks()

    if save_video:
        imageio.mimwrite(output_file, frames, fps=30)

