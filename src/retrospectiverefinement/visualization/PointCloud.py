# Copyright (c) 2026 Aaron Kurda
# SPDX-License-Identifier: MIT
import numpy as np
from OpenGL.GL import *

class PointCloud:
    def __init__(self, points, model_matrix=np.eye(4)):
        # Store original points
        self.points = np.ascontiguousarray(points, dtype=np.float32)
        self.count = self.points.shape[0]

        self.model_matrix = model_matrix.astype(np.float32)

        # Create VBO
        self.vbo = glGenBuffers(1)
        glBindBuffer(GL_ARRAY_BUFFER, self.vbo)
        glBufferData(GL_ARRAY_BUFFER, self.points.nbytes, self.points, GL_STATIC_DRAW)
        glBindBuffer(GL_ARRAY_BUFFER, 0)

    def set_model_matrix(self, model_matrix):
        self.model_matrix = model_matrix.astype(np.float32)

    def draw(self, mode=GL_POINTS, color=(1,1,1), size=2.0):
        glColor3f(*color)
        glPointSize(size)

        glMatrixMode(GL_MODELVIEW)
        glPushMatrix()
        # Apply model matrix
        glMultMatrixf(self.model_matrix.T)  # transpose because OpenGL expects column-major

        glBindBuffer(GL_ARRAY_BUFFER, self.vbo)
        glEnableClientState(GL_VERTEX_ARRAY)
        glVertexPointer(3, GL_FLOAT, 0, None)

        glDrawArrays(mode, 0, self.count)

        glDisableClientState(GL_VERTEX_ARRAY)
        glBindBuffer(GL_ARRAY_BUFFER, 0)
        glPopMatrix()

    def delete(self):
        """Delete GPU buffers"""
        glDeleteBuffers(1, [self.vbo])