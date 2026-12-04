#!/usr/bin/env python3
"""Plot the estimated 2D ROS cloud. No inference, CBF or flight commands."""
import argparse
import threading

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import numpy as np
import rospy
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2


class CloudPlot:
    def __init__(self, topic='/bebop/depth/points_2d', max_age=1.0, extent=6.0):
        if max_age <= 0 or extent <= 0 or not np.isfinite([max_age, extent]).all():
            raise ValueError('max_age and extent must be finite and positive')
        self.max_age = max_age
        self.lock = threading.Lock()
        self.latest = None
        self.sequence = 0
        self.fig, self.ax = plt.subplots()
        self.ax.set(xlabel='x forward (m)', ylabel='y left (m)',
                    xlim=(-extent / 3, extent), ylim=(-extent * 2 / 3, extent * 2 / 3),
                    title='2D obstacles relative to the drone (base_link)')
        self.ax.set_aspect('equal', adjustable='box')
        self.ax.grid(True)
        self.ax.axhline(0, color='gray', linewidth=0.5)
        self.ax.axvline(0, color='gray', linewidth=0.5)
        self.scatter = self.ax.scatter([], [], s=10, c='tomato', label='Obstacles')
        self.ax.plot(0, 0, 'k>', markersize=10, label='Drone')
        self.status = self.ax.text(.02, .98, 'Waiting for cloud', transform=self.ax.transAxes,
                                   va='top')
        self.ax.legend(loc='lower left')
        self.sub = rospy.Subscriber(topic, PointCloud2, self.on_cloud, queue_size=1)

    def on_cloud(self, message):
        try:
            if message.header.frame_id.lstrip('/') != 'base_link':
                raise ValueError('Expected base_link; transform the cloud before plotting')
            points = np.asarray(list(point_cloud2.read_points(
                message, field_names=('x', 'y', 'z'), skip_nans=True)),
                dtype=float).reshape(-1, 3)
            points = points[np.isfinite(points).all(axis=1)]
            if len(points) and np.any(np.abs(points[:, 2]) > 1e-3):
                raise ValueError('Expected a flattened 2D cloud with z = 0')
            error = ''
        except Exception as exc:
            points, error = np.empty((0, 3)), str(exc)
        # ROS callbacks only store data; all Matplotlib calls run on the GUI thread.
        with self.lock:
            self.sequence += 1
            self.latest = (points[:, :2], message.header.stamp, error, self.sequence)

    def update(self, _event):
        if rospy.is_shutdown():
            plt.close(self.fig)
            return None
        with self.lock:
            latest = self.latest
        points = None
        status = 'Waiting for /bebop/depth/points_2d'
        if latest is not None:
            xy, stamp, error, sequence = latest
            age = (rospy.Time.now() - stamp).to_sec()
            if error:
                status = error
            elif stamp == rospy.Time() or not -0.05 <= age < self.max_age:
                status = 'Cloud stale or timestamp invalid'
            elif not len(xy):
                status = 'Empty cloud: geometry unknown'
            else:
                points = xy
                status = '%d points | image age %.2f s' % (len(xy), age)
        self.scatter.set_offsets(np.empty((0, 2)) if points is None else points)
        self.status.set_text(status)
        return points

    def run(self):
        self.animation = FuncAnimation(self.fig, self.update, interval=100, blit=False,
                                       cache_frame_data=False)
        plt.show()
        rospy.signal_shutdown('Plot closed')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--topic', default='/bebop/depth/points_2d')
    parser.add_argument('--max-age', type=float, default=1.0)
    parser.add_argument('--extent', type=float, default=6.0)
    args = parser.parse_args(rospy.myargv()[1:])
    rospy.init_node('plot_cloud_2d', anonymous=True)
    CloudPlot(args.topic, args.max_age, args.extent).run()


if __name__ == '__main__':
    main()
