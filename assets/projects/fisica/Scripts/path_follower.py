class PathFollower(ScriptComponent):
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
            print("PathFollower: no NavMeshSurface found on '" + self.nav_surface_name + "'")
        elif not self.nav_surface.is_built():
            print("PathFollower: NavMeshSurface on '" + self.nav_surface_name + "' is not baked")

        self.target = self.scene.find(self.target_name)
        if self.target == None:
            print("PathFollower: no target object named '" + self.target_name + "'")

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
        self.path_handle = self.nav_surface.find_path(self.node.get_global_position(),
                                                       self.target.get_global_position())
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

        # Three plain numbers, not a Vec3 - reading a corner never allocates
        # anything, which is the whole point of the handle/index API over
        # the list of Vec3 instances find_path() used to return.
        px, py, pz = self.nav_surface.path_point(self.path_handle, self.path_index)
        point = Vec3(px, py, pz)

        position = self.node.get_global_position()
        if position.distance(point) <= self.point_reach_distance:
            self.path_index += 1
            return

        self.node.look_at(point)
        self.node.move_forward(self.move_speed * dt)

    def on_destroy(self):
        self._release_path()
