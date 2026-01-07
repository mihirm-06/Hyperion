import matplotlib.pyplot as plt
import matplotlib.animation as animation
import pandas as pd
import numpy as np
from sklearn.metrics import r2_score


# load files
true_df = pd.read_csv("data/true_positions.csv", dtype={'x': float, 'y': float, 'z': float})
meas_df = pd.read_csv("data/measurements.csv", dtype={'x': float, 'y': float, 'z': float})
trac_df = pd.read_csv("data/tracks.csv", dtype={'x': float, 'y': float, 'z': float})

##################
### EVALUATION ###
##################

true_pos = true_df[['x', 'y', 'z']].values
trac_pos = trac_df[['x', 'y', 'z']].values

# compute errors
errors = trac_pos - true_pos
rmse_per_axis = np.sqrt(np.mean(errors**2, axis=0))
mae_per_axis = np.mean(np.abs(errors), axis=0)
total_rmse = np.sqrt(np.mean(errors**2))
total_mae = np.mean(np.abs(errors))

# compute R^2 per axis
r2_x = r2_score(true_pos[:,0], trac_pos[:,0])
r2_y = r2_score(true_pos[:,1], trac_pos[:,1])
r2_z = r2_score(true_pos[:,2], trac_pos[:,2])

print("Tracking Metrics:")
print(f"  RMSE X: {rmse_per_axis[0]:.4f}, Y: {rmse_per_axis[1]:.4f}, Z: {rmse_per_axis[2]:.4f}, Total: {total_rmse:.4f}")
print(f"  MAE  X: {mae_per_axis[0]:.4f}, Y: {mae_per_axis[1]:.4f}, Z: {mae_per_axis[2]:.4f}, Total: {total_mae:.4f}")
print(f"  R²   X: {r2_x:.4f}, Y: {r2_y:.4f}, Z: {r2_z:.4f}")

#################
### ANIMATION ###
#################

# set up graph
fig = plt.figure()
ax = fig.add_subplot(111, projection='3d')

ax.set_xlim(true_df['x'].min() - 1, true_df['x'].max() + 1)
ax.set_ylim(true_df['y'].min() - 1, true_df['y'].max() + 1)
ax.set_zlim(true_df['z'].min() - 1, true_df['z'].max() + 1)

ax.set_xlabel("X")
ax.set_ylabel("Y")
ax.set_zlabel("Z")
ax.set_title("3D Radar Simulation: Target Motion")

# initialize points
true_point = ax.plot([], [], [], 'bo', label="True Position")[0]
meas_point = ax.plot([], [], [], 'rx', label="Measured Position")[0]
trac_point = ax.plot([], [], [], 'g^', label="Tracker Estimate")[0]
ax.legend()

def init():
    '''
    init(): initialize points
    No arguments
    '''
    true_point.set_data([], [])
    true_point.set_3d_properties([])
    meas_point.set_data([], [])
    meas_point.set_3d_properties([])
    trac_point.set_data([], [])
    trac_point.set_3d_properties([])
    return true_point, meas_point, trac_point

def update(frame):
    ''' 
    update(frame): update points for the current frame 
    Args: frame (int): current frame index
    '''
    # true position
    x_true = true_df['x'].iloc[frame]
    y_true = true_df['y'].iloc[frame]
    z_true = true_df['z'].iloc[frame]
    true_point.set_data([x_true], [y_true])
    true_point.set_3d_properties([z_true])

    # measured position
    x_meas = meas_df['x'].iloc[frame]
    y_meas = meas_df['y'].iloc[frame]
    z_meas = meas_df['z'].iloc[frame]
    meas_point.set_data([x_meas], [y_meas])
    meas_point.set_3d_properties([z_meas])

    # filtered position
    x_trac = trac_df['x'].iloc[frame]
    y_trac = trac_df['y'].iloc[frame]
    z_trac = trac_df['z'].iloc[frame]
    trac_point.set_data([x_trac], [y_trac])
    trac_point.set_3d_properties([z_trac])
    
    return true_point, meas_point, trac_point
# create animation
ani = animation.FuncAnimation(fig, update, frames=len(true_df), init_func=init, blit=True, interval=50)

plt.show()