# Depth-cloud CBF exercise

Hover the drone facing a box. Use the estimated 2D obstacle cloud to implement your own CBF and compare its velocity with a nominal goal-seeking velocity in one Matplotlib plot.

## 1. Start perception

First pull the latest commit. (To do it you just have to go to base repo [for eg: cd bebop_drone_ws/src] and then just type "git pull" on terminal and enter)


Start the Bebop driver using the [main instructions](../README.MD#2-usage-instructions) (specifically section2.2), then set up and run the [depth estimator](../bebop_depth_estimation/README.md) (most of you have already done it so just run 3rd section of depth estimation readme). It publishes `/bebop/depth/points_2d` in `base_link`.

Keep manual landing available. In a terminal with ROS and the workspace sourced, take off and hover facing the box:

```bash
rostopic pub -1 /bebop/takeoff std_msgs/Empty '{}'
```

Landing(KEEP THIS READY ALWAYS):

```bash
rostopic pub -1 /bebop/land std_msgs/Empty '{}'
```

## 2. Plot the 2D cloud

Install the plotting dependency once:

```bash
sudo apt install python3-matplotlib
```

In another terminal:

```bash
source /opt/ros/noetic/setup.bash
cd ~/bebop_drone_ws/src/cbf_depth_exercise/scripts
python3 plot_cloud_2d.py
```

The supplied [plot_cloud_2d.py](scripts/plot_cloud_2d.py) shows live obstacle points and the drone at `(0, 0)`. Coordinates are in metres: **x forward, y left**. Invalid or stale clouds are cleared. Mocap is not required.


## 3. Student task

Create your own script, using the supplied plotter as a starting point:

1. Subscribe to `/bebop/depth/points_2d` and keep obstacle points in `base_link`.
2. Define a goal relative to the drone, beyond the box. For example, use `(2, 0)` only if the box is closer than 2 m. The goal moves with the drone; this is a hovering sanity check.
3. Calculate a nominal goal-seeking velocity and implement your CBF based on this point cloud.
4. On the **same plot**, show the cloud, drone origin, goal and both velocity arrows starting at `(0, 0)`.
5. You can see the visualization given below to see how would your cbf implementation should looks like.


PS: Your script should visualize velocities only, without sending drone commands as this is just sanity check for your cbf implementation.

## Example visualization

![Example 2D obstacle cloud with the drone origin, goal, nominal velocity and CBF velocity](images/demo.png)

Blue dashed: nominal velocity toward the goal. Green solid: CBF velocity. Both arrows start at the drone origin.
