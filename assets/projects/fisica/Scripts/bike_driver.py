class BikeDriver(ScriptComponent):
    # Below this forward speed in km/h, the brake key still slows the bike
    # down instead of engaging reverse - matches what every driving game
    # does and avoids a jarring flip from forward gear to reverse.
    reverse_speed_threshold_kmh = 3.0
    # Scales set_steer() so the handlebar does not snap fully lock to lock.
    steer_amount = 1.0
    # Degrees of lean past which we print, so the console shows the lean
    # controller working without a print every single frame.
    lean_print_threshold = 20.0

    def on_start(self):
        print("BikeDriver on_start")
        self.motorcycle = self.node.get_component<Motorcycle>()
        self._was_past_lean_threshold = False

        if self.motorcycle == None:
            print("  no Motorcycle component on this object")
            return
        if not self.motorcycle.is_valid():
            print("  Motorcycle is not valid, the chassis needs a RigidBody")

    def on_update(self, dt):
        if self.motorcycle == None:
            return

        forward = key_down(KEY_W) or key_down(KEY_UP)
        back = key_down(KEY_S) or key_down(KEY_DOWN)
        left = key_down(KEY_A) or key_down(KEY_LEFT)
        right = key_down(KEY_D) or key_down(KEY_RIGHT)

        # Throttle and brake are each decided once, in full, so no path
        # below leaves one of them holding a stale value from a past frame.
        throttle = 0.0
        brake = 0.0

        if forward:
            throttle = 1.0
        elif back:
            if self.motorcycle.get_speed_kmh() > self.reverse_speed_threshold_kmh:
                brake = 1.0
            else:
                throttle = -1.0

        if left:
            self.motorcycle.set_steer(-self.steer_amount)
        elif right:
            self.motorcycle.set_steer(self.steer_amount)
        else:
            self.motorcycle.set_steer(0.0)

        if key_down(KEY_SPACE):
            brake = 1.0

        self.motorcycle.set_throttle(throttle)
        self.motorcycle.set_brake(brake)

        if key_pressed(KEY_R):
            self.motorcycle.reset_suspension()

        # get_current_lean_angle() returns radians; convert to degrees to
        # match this attribute and keep the console output readable.
        lean_degrees = self.motorcycle.get_current_lean_angle() * 57.29578
        past_threshold = abs(lean_degrees) > self.lean_print_threshold
        if past_threshold and not self._was_past_lean_threshold:
            print("BikeDriver lean angle (deg)")
            print(lean_degrees)
        self._was_past_lean_threshold = past_threshold
