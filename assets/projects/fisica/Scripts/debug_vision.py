class DebugVision(ScriptComponent):
    # Name of the GameObject this component watches for and reports on.
    target_name = "Player"
    # Half-angle would read as "45" for a 90 degree cone either way, so this
    # is the full cone width instead - matches what a designer sets on a
    # spotlight, not half of it.
    fov_degrees = 90.0
    vision_range = 8.0
    arrow_length = 2.0

    def on_start(self):
        self.target = None

    def on_update(self, dt):
        if self.target == None or self.target.is_disposed():
            self.target = self.scene.find(self.target_name)

        position = self.node.get_global_position()
        forward = self.node.get_forward()

        draw_arrow(position, position + forward.scale(self.arrow_length), 255, 255, 0)
        draw_circle(position, Vec3(0.0, 1.0, 0.0), self.vision_range, 0, 160, 255)

        if self.target == None:
            return

        target_position = self.target.get_global_position()
        to_target = direction_to(position, target_position)
        if to_target == None:
            return

        angle = angle_between(forward, to_target)
        in_range = position.distance(target_position) <= self.vision_range
        if in_range and angle <= self.fov_degrees * 0.5:
            draw_line(position, target_position, 0, 255, 0)
        else:
            draw_line(position, target_position, 255, 0, 0)
