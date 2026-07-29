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
from functions import run_impulse_simulation

'''
This code is to simulate collision with different objects at different locations in high and low speed.
'''

# Define the values for iteration
collision_object = 'ball'
collision_speed = 0.6
collision_location = 40

# Call the simulation function with current values
xml_path = '../models/models_for_CM_exp/imp_' + collision_object + '.xml'
# xml model file for confusion matrix, need to manually change 'constant', 'exp', 'linear'
save_data_BasePath = 'results/'
if not os.path.exists(save_data_BasePath):
    os.makedirs(save_data_BasePath)
save_data_path = '_'.join(
    [save_data_BasePath + '/demo', str(collision_speed), str(collision_location), collision_object]) + '.csv'
run_impulse_simulation.run_simulation(collision_speed=collision_speed, collision_location=collision_location,
                                      simulation_time=300, xml_path=xml_path, save_data_path=save_data_path,
                                      GUI2show=True)
