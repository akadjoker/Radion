class CarDriver(ScriptComponent):
    # Below this forward speed in km/h, the brake key still slows the car
    # down instead of engaging reverse - matches what every driving game
    # does and avoids a jarring flip from forward gear to reverse.
    reverse_speed_threshold_kmh = 3.0
    # Scales set_steer() so the wheels do not snap fully lock to lock.
    steer_amount = 1.0

    def on_start(self):
        print("CarDriver on_start")
        self.vehicle = self.node.get_component<Vehicle>()

        if self.vehicle == None:
            print("  no Vehicle component on this object")
            return
        if not self.vehicle.is_valid():
            print("  Vehicle is not valid, the chassis needs a RigidBody")

    def on_update(self, dt):
        if self.vehicle == None:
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
            if self.vehicle.get_speed_kmh() > self.reverse_speed_threshold_kmh:
                brake = 1.0
            else:
                throttle = -1.0

        if left:
            self.vehicle.set_steer(self.steer_amount)
        elif right:
            self.vehicle.set_steer(-self.steer_amount)
        else:
            self.vehicle.set_steer(0.0)

        if key_down(KEY_SPACE):
            brake = 1.0

        self.vehicle.set_throttle(throttle)
        self.vehicle.set_brake(brake)

        if key_pressed(KEY_R):
            self.vehicle.reset_suspension()
