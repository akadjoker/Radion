# Zero-allocation path follower: every call below is a *_xyz native, in and
# out, so on_update() never builds a Vec3 instance and never puts pressure
# on the GC no matter how many of these run at once. path_follower.py is the
# same behaviour written the readable way, with Vec3 - reach for that one for
# a script that does not run every frame; reach for this one when it does.
class HotNpc(ScriptComponent):
    # Name of the GameObject carrying the NavMeshSurface component.
    nav_surface_name = "NavMesh"
    # Name of the GameObject to walk towards.
    target_name = "Target"
    move_speed = 3.0
    # How close to a corner counts as "arrived", before moving on to the next one.
    point_reach_distance = 0.5

    def on_start(self):
        self.nav_surface = None
        nav_object = self.scene.find(self.nav_surface_name)
        if nav_object != None:
            self.nav_surface = nav_object.get_component(NavMeshSurface)

        if self.nav_surface == None:
            print("HotNpc: no NavMeshSurface found on '" + self.nav_surface_name + "'")
        elif not self.nav_surface.is_built():
            print("HotNpc: NavMeshSurface on '" + self.nav_surface_name + "' is not baked")

        self.target = self.scene.find(self.target_name)
        if self.target == None:
            print("HotNpc: no target object named '" + self.target_name + "'")

        # -1 is PathPool's "no path" handle - never a valid slot, so every
        # check below can just compare against it instead of tracking a
        # separate has-a-path flag.
        self.path_handle = -1
        self.path_index = 0

        self._request_path()

    def _request_path(self):
        self._release_path()
        if self.nav_surface == None or self.target == None or not self.nav_surface.is_built():
            return
        fx, fy, fz = self.node.get_global_position_xyz()
        tx, ty, tz = self.target.get_global_position_xyz()
        self.path_handle = self.nav_surface.find_path_xyz(fx, fy, fz, tx, ty, tz)
        self.path_index = 0

    def _release_path(self):
        if self.path_handle != -1:
            self.nav_surface.path_release(self.path_handle)
            self.path_handle = -1

    def on_update(self, dt):
        if self.path_handle == -1:
            self._request_path()
            return

        count = self.nav_surface.path_point_count(self.path_handle)
        if self.path_index >= count:
            # Whole route walked - free the C++-side slot and ask for a
            # fresh one in case the target has since moved.
            self._request_path()
            return

        px, py, pz = self.nav_surface.path_point(self.path_handle, self.path_index)

        cx, cy, cz = self.node.get_global_position_xyz()
        dx = px - cx
        dy = py - cy
        dz = pz - cz
        distance = sqrt(dx * dx + dy * dy + dz * dz)

        if distance <= self.point_reach_distance:
            self.path_index += 1
            return

        self.node.look_at_xyz(px, py, pz, 0.0, 1.0, 0.0)
        self.node.move_forward(self.move_speed * dt)

    def on_destroy(self):
        self._release_path()
