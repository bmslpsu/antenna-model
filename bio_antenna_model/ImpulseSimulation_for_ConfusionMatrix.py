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
collision_objects = ['ball', 'box', 'triangle', 'ballBig', 'boxBig', 'triangleBig']
# collision_objects = ['boxBig']
collision_speeds = [0.06, 0.3, 0.6]
collision_locations = [20, 25, 30, 35, 40]
# Iterate over each combination of values
for collision_object in collision_objects:
    for collision_speed in collision_speeds:
        for collision_location in collision_locations:
            # Call the simulation function with current values
            xml_path = '../models/models_for_CM_exp/imp_' + collision_object + '.xml'
            # xml model file for confusion matrix, need to manually change 'constant', 'exp', 'linear'
            save_data_BasePath = 'results/results_for_ConfusionMatrix_demo'
            if not os.path.exists(save_data_BasePath):
                os.makedirs(save_data_BasePath)
            save_data_path = '_'.join(
            [save_data_BasePath+'/demo', str(collision_speed), str(collision_location), collision_object]) + '.csv'
            run_impulse_simulation.run_simulation(collision_speed=collision_speed, collision_location=collision_location,
                           simulation_time=300, xml_path=xml_path, save_data_path=save_data_path)
            print('_'.join([str(collision_speed), str(collision_location), collision_object, 'finished']))

