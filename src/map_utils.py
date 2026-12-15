import math
import numpy as np


class NavigationMap:

    def __init__(self, grid, resolution, ox, oy):
        self.grid = np.asarray(grid, dtype=np.int8)
        self.resolution = resolution
        self.ox = ox
        self.oy = oy

    def expand(self, xmin=-10.5, xmax=10.5,
               ymin=-9.5, ymax=9.5):

        r = self.resolution
        h, w = self.grid.shape

        left = max(0, math.ceil((self.ox-xmin)/r))
        bottom = max(0, math.ceil((self.oy-ymin)/r))

        right = max(
            0, math.ceil((xmax-self.ox-w*r)/r)
        )

        top = max(
            0, math.ceil((ymax-self.oy-h*r)/r)
        )

        self.grid = np.pad(
            self.grid,
            ((bottom, top), (left, right)),
            constant_values=-1
        )

        self.ox -= left*r
        self.oy -= bottom*r

    def world_to_cell(self, x, y):
        return (
            math.floor((x-self.ox)/self.resolution),
            math.floor((y-self.oy)/self.resolution)
        )

    def cell_to_world(self, cell):
        x, y = cell
        return (
            self.ox+(x+0.5)*self.resolution,
            self.oy+(y+0.5)*self.resolution
        )

    def contains(self, cell):
        x, y = cell
        h, w = self.grid.shape
        return 0 <= x < w and 0 <= y < h
