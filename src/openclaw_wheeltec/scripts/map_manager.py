#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
Map Manager for OpenClaw + WHEELTEC Integration.

Adapted for WHEELTEC robot:
  - Uses gmapping for SLAM (via turn_on_wheeltec_robot mapping.launch)
  - Uses WHEELTEC's own AMCL + TEB for navigation
  - srv imports from openclaw_wheeltec
"""

import rospy
import os
import subprocess
import signal
import rospkg
from std_srvs.srv import Trigger, TriggerResponse
from openclaw_wheeltec.srv import SaveMap, SaveMapResponse, ListMaps, ListMapsResponse, LoadMap, LoadMapResponse, DeleteMap, DeleteMapResponse, ClearRegion, ClearRegionResponse
from openclaw_wheeltec.srv import SaveRoute, SaveRouteResponse, ListRoutes, ListRoutesResponse, LoadRoute, LoadRouteResponse, DeleteRoute, DeleteRouteResponse
from std_msgs.msg import String
import json
import yaml

class MapManager:
    def __init__(self):
        rospy.init_node('map_manager')

        # Paths
        script_dir = os.path.dirname(os.path.realpath(__file__))
        self.maps_dir = os.path.join(script_dir, '..', 'maps')
        self.routes_dir = os.path.join(script_dir, '..', 'routes')
        if not os.path.exists(self.routes_dir):
            os.makedirs(self.routes_dir)

        self.mapping_process = None
        self.map_server_process = None

        # Route State
        self.active_route_pub = rospy.Publisher('/openclaw/active_route', String, queue_size=1, latch=True)

        # Services
        rospy.Service('~list_maps', ListMaps, self.handle_list_maps)
        rospy.Service('~save_map', SaveMap, self.handle_save_map)
        rospy.Service('~start_mapping', Trigger, self.handle_start_mapping)
        rospy.Service('~load_map', LoadMap, self.handle_load_map)
        rospy.Service('~delete_map', DeleteMap, self.handle_delete_map)
        rospy.Service('~clear_region', ClearRegion, self.handle_clear_region)

        # New Route Services
        rospy.Service('~list_routes', ListRoutes, self.handle_list_routes)
        rospy.Service('~save_route', SaveRoute, self.handle_save_route)
        rospy.Service('~load_route', LoadRoute, self.handle_load_route)
        rospy.Service('~delete_route', DeleteRoute, self.handle_delete_route)

        rospy.loginfo("Map Manager started (WHEELTEC). Directory: %s", self.maps_dir)
        
        # Auto-load first map if available
        self._auto_load_first_map()
        
        rospy.spin()

    def _auto_load_first_map(self):
        """Pick the first map in the maps directory and load it automatically."""
        try:
            files = os.listdir(self.maps_dir)
            maps = sorted([f.replace('.yaml', '') for f in files if f.endswith('.yaml')])
            
            if maps:
                first_map = maps[0]
                rospy.loginfo("Auto-loading first found map: %s", first_map)
                
                # Mock a request object for handle_load_map
                class MockRequest:
                    def __init__(self, name):
                        self.map_name = name
                
                self.handle_load_map(MockRequest(first_map))
            else:
                rospy.logwarn("No maps found in %s. Please create/scan a map first.", self.maps_dir)
        except Exception as e:
            rospy.logerr("Error during auto-load map: %s", str(e))

    def stop_process(self, process):
        """Robustly stop a process group with SIGINT, wait, and SIGKILL if necessary."""
        if process and process.poll() is None:
            pid = process.pid
            rospy.loginfo("Stopping process group (PGID: %d)...", pid)
            try:
                # Send SIGINT to the entire process group
                os.killpg(pid, signal.SIGINT)
                
                # Wait up to 5 seconds for it to exit
                for _ in range(50):
                    if process.poll() is not None:
                        rospy.loginfo("Process group stopped cleanly.")
                        return True
                    rospy.sleep(0.1)
                
                # If still alive, force kill the group
                rospy.logwarn("Process group still alive, sending SIGKILL.")
                os.killpg(pid, signal.SIGKILL)
                process.wait()
                return True
            except Exception as e:
                rospy.logerr("Error stopping process group: %s", str(e))
                # Fallback to single process kill
                process.kill()
                return False
        return True

    def handle_list_maps(self, req):
        files = os.listdir(self.maps_dir)
        maps = [f.replace('.yaml', '') for f in files if f.endswith('.yaml')]
        return ListMapsResponse(success=True, maps=maps)

    def handle_save_map(self, req):
        map_path = os.path.join(self.maps_dir, req.map_name)
        rospy.loginfo("Saving map to: %s", map_path)

        try:
            subprocess.check_call(["rosrun", "map_server", "map_saver", "-f", map_path])
            return SaveMapResponse(success=True, message="Map saved successfully.")
        except Exception as e:
            return SaveMapResponse(success=False, message=str(e))

    def handle_start_mapping(self, req):
        if self.mapping_process and self.mapping_process.poll() is None:
            return TriggerResponse(success=False, message="Mapping already in progress.")

        try:
            # Stop existing map server / navigation if any
            if self.map_server_process:
                self.stop_process(self.map_server_process)
                self.map_server_process = None
                rospy.sleep(1.0) # Grace period for ROS master cleanup

            rospy.loginfo("Starting Mapping (gmapping for WHEELTEC)...")
            # Using absolute path via rospkg is safer than relative strings
            rp = rospkg.RosPack()
            pkg_path = rp.get_path('turn_on_wheeltec_robot')
            launch_path = os.path.join(pkg_path, 'launch', 'include', 'algorithm_gmapping.launch')
            
            self.mapping_process = subprocess.Popen(["roslaunch", launch_path], preexec_fn=os.setpgrp)
            rospy.loginfo("Mapping process Popen called. Returning response to client.")
            return TriggerResponse(success=True, message="Mapping started (gmapping). Please wait 10s for the map to appear.")
        except Exception as e:
            return TriggerResponse(success=False, message=str(e))

    def handle_load_map(self, req):
        map_path = os.path.join(self.maps_dir, req.map_name + ".yaml")
        if not os.path.exists(map_path):
            return LoadMapResponse(success=False, message="Map file not found.")

        try:
            # Stop mapping if running
            if self.mapping_process:
                self.stop_process(self.mapping_process)
                self.mapping_process = None
                rospy.sleep(1.0)

            # Stop previous map server / navigation
            if self.map_server_process:
                self.stop_process(self.map_server_process)
                rospy.sleep(1.0)

            rospy.loginfo("Loading map & starting navigation: %s", map_path)
            # Find the dynamic navigation launch file within openclaw_wheeltec
            rp = rospkg.RosPack()
            pkg_path = rp.get_path('openclaw_wheeltec')
            nav_launch_path = os.path.join(pkg_path, 'launch', 'navigation_dynamic.launch')
            
            cmd = ["roslaunch", nav_launch_path, "map_file:=" + map_path]
            self.map_server_process = subprocess.Popen(cmd)
            return LoadMapResponse(success=True, message="Map loaded and Navigation started.")
        except Exception as e:
            return LoadMapResponse(success=False, message=str(e))

    def handle_delete_map(self, req):
        yaml_path = os.path.join(self.maps_dir, req.map_name + ".yaml")
        pgm_path = os.path.join(self.maps_dir, req.map_name + ".pgm")
        rospy.loginfo("Deleting map: %s", req.map_name)

        try:
            if os.path.exists(yaml_path): os.remove(yaml_path)
            if os.path.exists(pgm_path): os.remove(pgm_path)
            return DeleteMapResponse(success=True, message="Map deleted.")
        except Exception as e:
            return DeleteMapResponse(success=False, message=str(e))

    def handle_clear_region(self, req):
        yaml_path = os.path.join(self.maps_dir, req.map_name + ".yaml")
        pgm_path = os.path.join(self.maps_dir, req.map_name + ".pgm")
        if not os.path.exists(yaml_path) or not os.path.exists(pgm_path):
            return ClearRegionResponse(success=False, message="Map files not found.")

        try:
            with open(yaml_path, 'r') as f:
                map_info = yaml.safe_load(f)

            resolution = map_info.get('resolution', 0.05)
            origin = map_info.get('origin', [0, 0, 0])
            origin_x, origin_y = origin[0], origin[1]

            def get_pixel_bounds(width, height):
                c1 = int((req.x_min - origin_x)/resolution)
                c2 = int((req.x_max - origin_x)/resolution)
                r1 = int(height - 1 - (req.y_min - origin_y)/resolution)
                r2 = int(height - 1 - (req.y_max - origin_y)/resolution)
                c1, c2 = sorted([c1, c2])
                r1, r2 = sorted([r1, r2])
                c1 = max(0, min(width, c1))
                c2 = max(0, min(width, c2))
                r1 = max(0, min(height, r1))
                r2 = max(0, min(height, r2))
                return c1, r1, c2, r2

            try:
                import cv2
                img = cv2.imread(pgm_path, cv2.IMREAD_GRAYSCALE)
                if img is None: raise Exception("CV2 read None")
                height, width = img.shape
                c1, r1, c2, r2 = get_pixel_bounds(width, height)
                img[r1:r2, c1:c2] = 254
                cv2.imwrite(pgm_path, img)
            except Exception:
                from PIL import Image
                img = Image.open(pgm_path)
                width, height = img.size
                pixels = img.load()
                c1, r1, c2, r2 = get_pixel_bounds(width, height)
                for x in range(c1, c2):
                    for y in range(r1, r2):
                        pixels[x, y] = 254
                img.save(pgm_path)

            rospy.loginfo("Region cleared in map %s.", req.map_name)

            class AttrDict: pass
            req_load = AttrDict()
            req_load.map_name = req.map_name
            self.handle_load_map(req_load)

            return ClearRegionResponse(success=True, message="Map updated successfully. Reloading map to display changes.")
        except Exception as e:
            rospy.logerr("Clear region error: %s", str(e))
            return ClearRegionResponse(success=False, message=str(e))

    # --- Route Management ---

    def handle_list_routes(self, req):
        try:
            files = os.listdir(self.routes_dir)
            routes = sorted([f.replace('.json', '') for f in files if f.endswith('.json')])
            return ListRoutesResponse(success=True, routes=routes)
        except Exception as e:
            return ListRoutesResponse(success=False, routes=[])

    def handle_save_route(self, req):
        try:
            file_path = os.path.join(self.routes_dir, req.route_name + ".json")
            # Validate JSON string
            data = json.loads(req.route_json)
            with open(file_path, 'w') as f:
                json.dump(data, f, indent=2)
            rospy.loginfo("Saved route: %s", req.route_name)
            return SaveRouteResponse(success=True, message="Route saved successfully.")
        except Exception as e:
            return SaveRouteResponse(success=False, message="Save error: " + str(e))

    def handle_load_route(self, req):
        try:
            file_path = os.path.join(self.routes_dir, req.route_name + ".json")
            if not os.path.exists(file_path):
                return LoadRouteResponse(success=False, message="Route file not found.")
            
            with open(file_path, 'r') as f:
                content = f.read()
            
            # Publish to active route topic
            self.active_route_pub.publish(content)
            rospy.loginfo("Loaded route: %s", req.route_name)
            return LoadRouteResponse(success=True, message="Route loaded and broadcasted.")
        except Exception as e:
            return LoadRouteResponse(success=False, message="Load error: " + str(e))

    def handle_delete_route(self, req):
        try:
            file_path = os.path.join(self.routes_dir, req.route_name + ".json")
            if os.path.exists(file_path):
                os.remove(file_path)
                return DeleteRouteResponse(success=True, message="Route deleted.")
            return DeleteRouteResponse(success=False, message="Route not found.")
        except Exception as e:
            return DeleteRouteResponse(success=False, message="Delete error: " + str(e))

if __name__ == '__main__':
    try:
        MapManager()
    except rospy.ROSInterruptException:
        pass
