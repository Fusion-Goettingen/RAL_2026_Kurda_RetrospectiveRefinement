# Copyright (c) 2026 Aaron Kurda
# SPDX-License-Identifier: MIT
# At the very beginning of cli.py, before visualization imports
import os
import sys
os.environ["SDL_VIDEODRIVER"] = "x11"
os.environ["PYOPENGL_PLATFORM"] = "glx"
#sys.argv.remove("--x11")


import pygame
import OpenGL
from retrospectiverefinement.visualization.PointCloud import PointCloud
import numpy as np
from OpenGL.GLU import gluLookAt, gluPerspective
from OpenGL.GL import glLoadIdentity, glMatrixMode, glClearColor, glEnable, glClear, glReadPixels, GL_RGBA, GL_UNSIGNED_BYTE
from datetime import datetime
from pathlib import Path
from PIL import Image

import os
os.environ['SDL_VIDEO_CENTERED'] = '1'  # Center window (optional)
os.environ['SDL_VIDEO_X11_NET_WM_BYPASS_COMPOSITOR'] = '0'  # Linux

class Visualizer:
    def __init__(self,width=800,height=600,window_name="Visualization"):
        self.running = False

        self.camera_target = np.array([0.0, 0.0, 0.0])  # Point camera looks at
        self.camera_radius = 60.0                        # Distance from target
        self.camera_theta = 0.0                          # Horizontal angle (radians)
        self.camera_phi = np.pi / 4                      # Vertical angle (radians)
        self.mouse_last_pos = None
        self.mouse_dragging = False
        self.mouse_rotate_speed = 0.005
        self.mouse_zoom_speed = 1

        self.screenshot_dir = Path(__file__).parent.parent.parent.parent.joinpath("screenshots").resolve()
        os.makedirs(self.screenshot_dir, exist_ok=True)

        pygame.init()
        info = pygame.display.Info()
        modes = pygame.display.list_modes()
        if width is not None and height is not None:
            self.width = width
            self.height = height
        elif modes and modes[0]:
            self.width, self.height = modes[0]
        else:
            self.width, self.height = info.current_w, info.current_h
        

        self.screen = pygame.display.set_mode((self.width, self.height), pygame.DOUBLEBUF | pygame.OPENGL)
        pygame.display.set_caption(window_name)

        glClearColor(0.1, 0.1, 0.1, 1.0)
        glEnable(OpenGL.GL.GL_DEPTH_TEST)

        # Perspective projection
        glMatrixMode(OpenGL.GL.GL_PROJECTION)
        glLoadIdentity()
        gluPerspective(
            60.0,                    # FOV
            self.width / self.height,          # aspect
            0.1,                     # near
            1000.0                   # far
        )

        self.poses = {}
        self.trajectory = np.zeros((0,3))
        self.pointclouds = {}
        self.pointcloud_positions = np.zeros((0,3))

        self.constraints = None
        
    
    def draw(self):
        glMatrixMode(OpenGL.GL.GL_MODELVIEW)
        glLoadIdentity()

        self.update_camera_view()

        glClear(OpenGL.GL.GL_COLOR_BUFFER_BIT | OpenGL.GL.GL_DEPTH_BUFFER_BIT)
        for pointcloud in self.pointclouds.values():
            pointcloud.draw(mode=OpenGL.GL.GL_POINTS, color=(1,1,1), size=2)

        if self.constraints is not None:
            self.constraints.draw(mode=OpenGL.GL.GL_POINTS, color=(1,1,0), size=8)

        # Draw (entire) trajectory
        if len(self.trajectory) > 1:
            OpenGL.GL.glColor3f(1.0, 0.0, 0.0)
            OpenGL.GL.glLineWidth(2.0)

            OpenGL.GL.glEnableClientState(OpenGL.GL.GL_VERTEX_ARRAY)
            OpenGL.GL.glVertexPointer(3, OpenGL.GL.GL_FLOAT, 0, self.trajectory)
            OpenGL.GL.glDrawArrays(OpenGL.GL.GL_LINE_STRIP, 0, len(self.trajectory))
            OpenGL.GL.glDisableClientState(OpenGL.GL.GL_VERTEX_ARRAY)

        if len(self.pointcloud_positions) > 0:
            OpenGL.GL.glColor3f(0.0, 1.0, 0.0)
            OpenGL.GL.glPointSize(10.0)

            OpenGL.GL.glEnableClientState(OpenGL.GL.GL_VERTEX_ARRAY)
            OpenGL.GL.glVertexPointer(3, OpenGL.GL.GL_FLOAT, 0, self.pointcloud_positions)
            OpenGL.GL.glDrawArrays(OpenGL.GL.GL_POINTS, 0, len(self.pointcloud_positions))
            OpenGL.GL.glDisableClientState(OpenGL.GL.GL_VERTEX_ARRAY)

        # Drawing the model matrices of the pointclouds aswell


        pygame.display.flip()

    def update_or_insert_pointcloud(self, id, new_points, pose=None):
        pointcloud_pose = pose
        if pointcloud_pose == None:
            pointcloud_pose = self.poses[id]

        if id in self.pointclouds.keys():
            self.pointclouds[id].delete()

        self.pointclouds[id] = PointCloud(new_points, pointcloud_pose)

        self.pointcloud_positions = np.zeros((len(self.pointclouds),3))
        for i, pointcloud in enumerate(self.pointclouds.values()):
            self.pointcloud_positions[i] = pointcloud.model_matrix[:3,-1]

    def update_constraints(self,constraints):
        if self.constraints is not None:
            self.constraints.delete()
        self.constraints = PointCloud(constraints, np.eye(4))

    def delete_pointcloud(self, id):
        del self.pointclouds[id]

    def delete_nonexistent_pointclouds(self, ids):
        for key in list(self.pointclouds.keys()):
            if key not in ids:
                self.pointclouds[key].delete()
                del self.pointclouds[key]


    def update_or_insert_poses(self,id_pose_dict):
        self.poses = self.poses | id_pose_dict    
        # Updating the model matrices of pointclouds
        for pointcloud_id, pointcloud in self.pointclouds.items():
            pointcloud.set_model_matrix(self.poses[pointcloud_id])

        # Updating the trajectory
        trajectory = np.zeros((len(self.poses),3))
        trajectory[:len(self.trajectory)] = self.trajectory
        for id, pose in id_pose_dict.items():
            trajectory[id-1] = pose[:3,-1]
        self.trajectory = trajectory



    def get_camera_position(self):
        # Spherical coordinates relative to origin
        x = self.camera_radius * np.cos(self.camera_phi) * np.cos(self.camera_theta)
        y = self.camera_radius * np.cos(self.camera_phi) * np.sin(self.camera_theta)
        z = self.camera_radius * np.sin(self.camera_phi)
        
        # Offset by target position
        return self.camera_target + np.array([x, y, z])

    def update_camera_view(self):
        """Set up the camera view using gluLookAt"""
        glMatrixMode(OpenGL.GL.GL_MODELVIEW)
        glLoadIdentity()
        
        camera_pos = self.get_camera_position()
        up = np.array([0.0, 0.0, 1.0])  # Z-up coordinate system
        
        gluLookAt(
            *camera_pos,           # Eye position
            *self.camera_target,   # Target position
            *up                    # Up vector
        )

    def reset_camera(self):
        """Reset camera to default position"""
        self.camera_target = np.array([0.0, 0.0, 0.0])
        self.camera_radius = 60.0
        self.camera_theta = 0.0
        self.camera_phi = np.pi / 4
    
    def handle_mouse_motion(self, rel_x, rel_y):
        """Handle mouse drag for camera rotation"""
        if self.mouse_dragging:
            # Rotate camera around target
            self.camera_theta -= rel_x * self.mouse_rotate_speed
            self.camera_phi += rel_y * self.mouse_rotate_speed
            
            # Clamp phi to avoid gimbal lock (prevent flipping)
            self.camera_phi = np.clip(self.camera_phi, -np.pi/2 + 0.1, np.pi/2 - 0.1)
    
    def handle_mouse_wheel(self, delta):
        """Handle mouse wheel for zoom"""
        self.camera_radius -= delta * self.mouse_zoom_speed
        self.camera_radius = np.clip(self.camera_radius, 1.0, 500.0)  # Clamp zoom range
    
    def handle_mouse_button(self, button, pressed):
        """Handle mouse button press/release"""
        if button == 1:  # Left mouse button
            self.mouse_dragging = pressed

    def take_screenshot(self):
        """
        Capture the current OpenGL framebuffer and save as PNG.
        """
        try:
            pixels = glReadPixels(0, 0, self.width, self.height, GL_RGBA, GL_UNSIGNED_BYTE)
            image = np.frombuffer(pixels, dtype=np.uint8).reshape(self.height, self.width, 4)
            image = np.flipud(image)  # Flip vertically
            image = image[:, :, :3]
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            filename = f"{timestamp}.png"
            filepath = os.path.join(self.screenshot_dir, filename)
            img = Image.fromarray(image, 'RGB')
            img.save(filepath, 'PNG')
            print(f"✅ Screenshot saved: {filepath}")
            
        except Exception as e:
            print(f"❌ Screenshot failed: {e}")
        

import queue
def visualization_worker(command_queue, exit_event):
    viz = Visualizer(None, None, "Visualization")

    running = True
    while running:

        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN:
                # Close window
                if event.key == pygame.K_ESCAPE:
                    running = False
                # Reset camera
                elif event.key == pygame.K_r:
                    viz.reset_camera()
                # Take screenshot
                elif event.key == pygame.K_F11:
                    viz.take_screenshot()
            
            # Mouse motion for camera rotation
            elif event.type == pygame.MOUSEMOTION:
                rel_x, rel_y = event.rel
                viz.handle_mouse_motion(rel_x, rel_y)
            
            # Mouse wheel for zoom
            elif event.type == pygame.MOUSEWHEEL:
                viz.handle_mouse_wheel(event.y)
            
            # Mouse button for drag start/end
            elif event.type == pygame.MOUSEBUTTONDOWN:
                viz.handle_mouse_button(event.button, True)
            elif event.type == pygame.MOUSEBUTTONUP:
                viz.handle_mouse_button(event.button, False)

        # Process all pending messages
        try:
            while True:
                cmd, data = command_queue.get_nowait()
                if cmd == "quit":
                    running = False
                    break
                elif cmd == "poses":
                    viz.update_or_insert_poses(data)
                elif cmd == "pointcloud":
                    viz.update_or_insert_pointcloud(*data)
                elif cmd == "camera_target":
                    viz.camera_target = data
                elif cmd == "delete":
                    viz.delete_nonexistent_pointclouds(data)
                elif cmd == "constraints":
                    viz.update_constraints(data)

        except queue.Empty:
            pass

        viz.draw()

    exit_event.set()
    pygame.quit()


if __name__ == "__main__":

    import argparse
    from tqdm import tqdm
    from pathlib import Path
    from retrospectiverefinement.config_overrides import parse_overrides, apply_overrides
    from retrospectiverefinement.dataloaders.Dataloader import create_dataloader_from_config
    from retrospectiverefinement.config_parser import read_config, update_missing_fields
    import time
    
    parser = argparse.ArgumentParser(prog='Pipeline', description='Lidar Odometry Pipeline')
    parser.add_argument("-c", "--config", required=True)
    parser.add_argument('-v',"--visualize", action='store_true')
    parser.add_argument('-s',"--start", type=int, default=0)

    args, unknown = parser.parse_known_args()

    config = read_config(args.config)
    overrides = parse_overrides(unknown)
    apply_overrides(config,overrides)
    update_missing_fields(config)
    dataloader = create_dataloader_from_config(config.dataloader)

    from multiprocessing import Queue, Process, Event
    viz_queue = Queue(maxsize=10)
    viz_exit_event = Event()
    viz_process = Process(
        target=visualization_worker,
        args=(viz_queue, viz_exit_event),
    )
    viz_process.start()

    gt_poses = dataloader.gt_poses()

    nodes = {j: e for j, e in enumerate(gt_poses)}
    viz_queue.put(("poses", nodes))

    for i in tqdm(range(args.start,len(dataloader))):
        timestamp, points, point_timestamps, max_distance = dataloader[i]
        if i == 0:
            continue

        if viz_process and not viz_exit_event.is_set():
            viz_queue.put(("pointcloud", (i, np.array(points),None)))
            viz_queue.put(("camera_target",gt_poses[i][:3, -1]))

            first = max(0,i)
            _except = {j: e for j, e in enumerate(gt_poses[first:i+1],first)}
            viz_queue.put(("delete",_except))

            time.sleep(0.1)