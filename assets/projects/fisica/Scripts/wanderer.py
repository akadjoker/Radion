class Wanderer(ScriptComponent):
    # Metres from the origin point the NPC is allowed to wander to.
    wander_radius = 8.0
    # Name of the GameObject carrying the NavMeshSurface component.
    nav_surface_name = "NavMesh"

    def on_start(self):
        self.agent = self.node.get_component(Agent)

        if self.agent == None:
            print("Wanderer: no Agent component on this object")
            return

        self.nav_surface = None
        nav_object = self.scene.find(self.nav_surface_name)
        if nav_object != None:
            self.nav_surface = nav_object.get_component(NavMeshSurface)

        if self.nav_surface == None:
            print("Wanderer: no NavMeshSurface found on '" + self.nav_surface_name + "'")
        elif not self.nav_surface.is_built():
            print("Wanderer: NavMeshSurface on '" + self.nav_surface_name + "' is not baked")

        self.origin = self.node.get_global_position()
        self._pick_new_goal()

    def _pick_new_goal(self):
        if self.nav_surface == None:
            return
        point = self.nav_surface.random_point(self.origin, self.wander_radius)
        if point != None:
            self.agent.set_goal(point)

    def on_update(self, dt):
        if self.agent == None:
            return

        if self.agent.goal_reached():
            self._pick_new_goal()
