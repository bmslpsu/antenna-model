from script import run_collision

# Define the values for iteration
collision_objects = ['ball', 'box', 'triangle', 'ballBig', 'boxBig', 'triangleBig']
# collision_objects = ['boxBig']
collision_speeds = [0.027, 0.135, 0.27]
collision_locations = [20, 25, 30, 35, 40]
# Iterate over each combination of values
for collision_object in collision_objects:
    for collision_speed in collision_speeds:
        for collision_location in collision_locations:
            model_path = '../models/rob_' + collision_object + '.xml'
            save_path = '_'.join(['./results_demo/demo', str(collision_speed), str(collision_location), collision_object]) + '.csv'
            # Call the simulation function with current values
            run_collision.run_simulation(model_path, save_path, collision_speed, collision_location, False)
            print('_'.join([str(collision_speed), str(collision_location), collision_object, 'finished']))

