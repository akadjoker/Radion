class RoadBuilder(ScriptComponent):
    # Metres, applied to every point set_point_width() below touches.
    point_width = 6.0

    def on_start(self):
        print("RoadBuilder on_start")
        self.road = self.node.get_component(Road)

        if self.road == None:
            print("  no Road component on this object")
            return

        print("  point count")
        print(self.road.get_point_count())
        print("  valid")
        print(self.road.is_valid())

    def on_update(self, dt):
        if self.road == None:
            return

        if key_pressed(KEY_W):
            count = self.road.get_point_count()
            for index in range(count):
                self.road.set_point_width(index, self.point_width)
            print("RoadBuilder set every point width to")
            print(self.point_width)

        if key_pressed(KEY_R):
            self.road.rebuild()
            print("RoadBuilder rebuild, valid")
            print(self.road.is_valid())
